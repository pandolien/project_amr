// CTracking 테스트: 샘플 팔이 3차원 곡선을 따라가는 시험 (등속, 제어 방법 비교, 물건 무게, 한계, 잘못된 입력)
#include <math.h>
#include <stdio.h>

#include "CTracking/CurveTracker.h"

using namespace simul;
using namespace simul::tracking;

namespace {

int g_fail = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL: %s\n", what);
        ++g_fail;
    }
}

urdf::Robot load(const char* file) {
    urdf::Robot r;
    String err;
    if (!urdf::LoadUrdf(String(SIMUL_TEST_DATA_DIR) + "/Object/samples/" + file, &r, &err)) {
        printf("load failed: %s\n", err.c_str());
        ++g_fail;
    }
    return r;
}

TrackStats run(const urdf::Robot& r, const char* name, double speed, ControlMode mode, double payload) {
    CurveTracker t;
    TrackSettings s;
    s.speed = speed;
    s.mode = mode;
    s.payload = payload;
    String err;
    const int tool = DefaultToolLink(r);
    if (!t.Setup(r, urdf::JointValues(), tool, DefaultCurvePoints(r, urdf::JointValues(), tool), s, &err)) check(false, err.c_str());
    t.Run();
    const TrackStats st = t.Stats();
    printf("  %-22s %.1f m/s  max %5.1f mm  rms %5.1f mm  speed %.2f..%.2f  torque %.2f  velocity %.2f\n", name, speed, st.maxError * 1e3,
           st.rmsError * 1e3, st.minSpeed, st.maxSpeed, st.peakTorqueRatio, st.peakVelocityRatio);
    return st;
}

void testCompare(const urdf::Robot& arm) {
    check(arm.links[static_cast<size_t>(DefaultToolLink(arm))].name == "tool", "default tool link");
    const TrackStats slow = run(arm, "feedback", 0.3, kFeedback, 0.0);
    const TrackStats fast = run(arm, "feedback", 1.2, kFeedback, 0.0);
    const TrackStats ff = run(arm, "feedforward", 1.2, kFeedforward, 0.0);
    const TrackStats load = run(arm, "feedforward + 0.5 kg", 1.2, kFeedforward, 0.5);
    check(fast.maxError > 3.0 * slow.maxError, "feedback error grows with speed");
    check(ff.maxError < 0.2 * fast.maxError, "feedforward is much closer");
    check(load.maxError > 4.0 * ff.maxError, "unknown payload brings the error back");
    check(ff.minSpeed > 1.2 * 0.95 && ff.maxSpeed < 1.2 * 1.05, "feedforward keeps constant speed");
    check(ff.peakTorqueRatio <= 1.0, "torque limit");
}

void testStepMatchesRun(const urdf::Robot& arm) {
    const int tool = DefaultToolLink(arm);
    const Array<dhVector> pts = DefaultCurvePoints(arm, urdf::JointValues(), tool);
    CurveTracker a, b;
    check(a.Setup(arm, urdf::JointValues(), tool, pts, TrackSettings()) && b.Setup(arm, urdf::JointValues(), tool, pts, TrackSettings()), "setup");
    check(a.Values().size() > 0 && a.Target().Norm(pts[0]) < 1e-4, "starts on the curve");
    a.Run();
    for (int i = 0; i < 100000 && !b.Done(); i++) b.Step(i % 3 == 0 ? 0.0007 : 0.0166);   // 화면 갱신 간격이 들쭉날쭉해도 결과는 같다
    check(a.Samples().size() == b.Samples().size() && a.Stats().maxError == b.Stats().maxError, "same result for any frame interval");
    check(fabs(a.Samples().back().distance - a.Path().Length()) < 1e-9, "reaches the end");
}

void testGripper() {   // mimic 손가락이 있는 팔
    const urdf::Robot r = load("arm_gripper.urdf");
    check(run(r, "gripper feedforward", 0.6, kFeedforward, 0.0).maxError < 0.01, "gripper arm follows");
}

void testBadInput(const urdf::Robot& arm) {
    const int tool = DefaultToolLink(arm);
    CurveTracker t;
    String err;
    Array<dhVector> pts = DefaultCurvePoints(arm, urdf::JointValues(), tool);
    pts[3] = dhVector(5, 0, 1);
    check(!t.Setup(arm, urdf::JointValues(), tool, pts, TrackSettings(), &err) && !err.empty() && !t.Ready() && t.Done(), "unreachable point");
    t.Step(0.1);
    check(t.Samples().empty(), "step without setup does nothing");
    pts[0] = dhVector(5, 0, 1);
    check(!t.Setup(arm, urdf::JointValues(), tool, pts, TrackSettings(), &err), "unreachable start");
    pts = DefaultCurvePoints(arm, urdf::JointValues(), tool);
    TrackSettings s;
    s.speed = 0.0;
    check(!t.Setup(arm, urdf::JointValues(), tool, pts, s, &err), "zero speed");
    check(!t.Setup(arm, urdf::JointValues(), -1, pts, TrackSettings(), &err), "no tool link");
    pts.resize(1);
    check(!t.Setup(arm, urdf::JointValues(), tool, pts, TrackSettings(), &err), "one point");
    const urdf::Robot box = load("camera_scene.urdf");
    check(DefaultToolLink(box) < 0 || !DefaultCurvePoints(box, urdf::JointValues(), DefaultToolLink(box)).empty(), "robot without arm");
}

}  // namespace

int main() {
    const urdf::Robot arm = load("arm.urdf");
    testCompare(arm);
    testStepMatchesRun(arm);
    testGripper();
    testBadInput(arm);
    if (g_fail) return 1;
    printf("test_ctracking: OK\n");
    return 0;
}
