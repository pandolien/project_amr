// 다리 신경망 테스트: 파일 읽기와 오류, 손으로 계산한 작은 신경망, 학습된 가중치와 정답 표 비교, 엔진에서 관절 움직이기
#include <math.h>
#include <stdio.h>

#include "3d/dhMat.h"
#include "CBase/File.h"
#include "CLegNet/LegNet.h"
#include "CSimul/LegWalk.h"
#include "FakeSimBackend.h"

using namespace simul;
using namespace simul::legnet;

namespace {

int g_fail = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL: %s\n", what);
        ++g_fail;
    }
}
bool near(double a, double b, double tol = 1e-6) { return fabs(a - b) <= tol; }

String readData(const char* name) {
    Array<unsigned char> b;
    String err;
    if (!ReadAllBytes(String(SIMUL_TEST_DATA_DIR) + "/Object/legnet/" + name, &b, &err)) return String();
    return String(reinterpret_cast<const char*>(b.data()), b.size());
}

void testSmallNet() {
    // 가운데 1칸: h = tanh(1*x0 + 2*sin + 3*cos + 0.5), 출력 k = (k*h + 0.1) * 30
    String t = "3 1 12\n1\n2\n3\n0.5\n";
    for (int k = 0; k < kJoints; k++) t += Format("%d\n0.1\n", k);
    LegNet net;
    String err;
    check(net.Parse(t, &err) && net.Hidden() == 1 && net.WeightCount() == 28, "작은 신경망을 읽는다");
    double d[kJoints];
    check(net.Eval(3.2, 0.25, d), "계산");   // x0 = 0, sin = 1, cos = 0
    const double h = tanh(2.5);
    check(near(d[0], 3.0) && near(d[5], (5 * h + 0.1) * 30) && near(d[11], (11 * h + 0.1) * 30), "손으로 계산한 값과 같다");

    check(!net.Parse("3 1 11\n", &err), "출력 수가 다르면 오류");
    check(!net.Parse("3 1 12\n1\n2\n", &err) && err.find("28") != String::npos, "가중치가 모자라면 오류");
    check(!net.Parse("3 1 12\n1\nabc\n", &err), "숫자가 아니면 오류");
    check(net.Ready() && net.Eval(3.2, 0.25, d) && near(d[0], 3.0), "실패해도 이전 내용은 그대로");
    Array<double> hidden;
    check(net.Eval(3.2, 0.25, d, &hidden) && hidden.size() == 1 && near(hidden[0], h), "가운데 칸의 값");
    LegNet empty;
    check(!empty.Eval(1.4, 0, d), "읽지 않은 신경망은 계산하지 않는다");
}

void testTable() {
    LegTable t;
    String err;
    check(t.Parse(readData("truth.csv"), &err), "정답 표를 읽는다");
    check(t.SpeedCount() == 2 && near(t.Speed(0), 1.4) && near(t.Speed(1), 5.0), "속도 두 가지");
    check(near(t.NearestSpeed(3.0), 1.4) && near(t.NearestSpeed(3.3), 5.0), "가장 가까운 속도");
    double a[kJoints], b[kJoints], m[kJoints];
    t.Eval(5.0, 0.0, a);
    check(near(a[kLeftKnee], 19.83, 0.02), "표의 값");
    t.Eval(5.0, 1.0, b);
    check(near(a[2], b[2]), "박자 1 은 박자 0 과 같다");
    t.Eval(5.0, 0.95, b);
    t.Eval(5.0, 0.975, m);
    check(near(m[2], (a[2] + b[2]) / 2, 1e-6), "마지막 줄과 첫 줄 사이를 잇는다");
    check(!t.Parse("h\nWalk,1.4,0,0\n", &err), "칸 수가 다르면 오류");
}

void testTrained() {
    LegTable t;
    String err;
    t.Parse(readData("truth.csv"), &err);
    const char* files[3] = {"net1.txt", "net2.txt", "net3.txt"};
    for (int f = 0; f < 3; f++) {
        LegNet net;
        check(net.Parse(readData(files[f]), &err) && net.WeightCount() == 268, "학습된 가중치를 읽는다");
        double sum = 0;
        int n = 0;
        for (int s = 0; s < 2; s++) {
            const int rows = s == 0 ? 29 : 20;
            for (int i = 0; i < rows; i++) {
                double a[kJoints], b[kJoints];
                t.Eval(t.Speed(s), static_cast<double>(i) / rows, a);
                net.Eval(t.Speed(s), static_cast<double>(i) / rows, b);
                for (int k = 0; k < kJoints; k++, n++) sum += (a[k] - b[k]) * (a[k] - b[k]);
            }
        }
        check(sqrt(sum / n) < 0.7, "배운 속도에서 정답과 평균 0.7도 안");
    }
}

// 배우는 과정: 뒤로 갈수록 정답에 가까워진다
void testLearning() {
    LegTable t;
    String err;
    t.Parse(readData("truth.csv"), &err);
    const int steps[7] = {0, 10, 30, 100, 300, 1000, 5000};
    for (int f = 1; f <= 3; f++) {
        double last = 1e9;
        for (int k = 0; k < 7; k++) {
            LegNet net;
            check(net.Parse(readData(Format("learn/net%d_%d.txt", f, steps[k]).c_str()), &err), "배우는 과정의 가중치를 읽는다");
            const double e = AverageError(net, t, 1.4) + AverageError(net, t, 5.0);
            check(e < last, "고칠수록 차이가 준다");
            last = e;
        }
    }
}

void addLegs(FakeBackend* b, const char* model, const char* prefix) {
    ObjectInfo o;
    o.name = model;
    o.kind = "robot";
    for (int k = 0; k < kJoints; k++) {
        JointInfo j;
        j.name = String(prefix) + kJointNames[k];
        j.kind = kJointRevoluteKind;
        o.joints.push_back(j);
    }
    b->objs.push_back(o);
}

void testWalk() {
    FakeBackend back;
    addLegs(&back, "a", "");
    addLegs(&back, "b", "b/");
    Engine e(&back);
    LegWalk w;
    LegTable t;
    LegNet net;
    String err;
    t.Parse(readData("truth.csv"), &err);
    net.Parse(readData("net1.txt"), &err);
    w.SetTable(t);
    w.SetNet(net);
    w.SetModels("a", "b");
    w.SetStart(1, 1.5, 0);
    w.SetInPlace(true);
    e.SetListener(&w);
    e.Start();
    e.Step(0.095);
    check(near(w.Phase(), 0.1, 1e-9), "1.4 m/s 는 0.95 초에 한 주기");
    e.Step(0.01);   // 앞 틱의 명령이 적용된다
    double want[kJoints];
    t.Eval(1.4, 0.1, want);
    check(near(back.objs[0].joints[kLeftKnee].value, dhRad(want[kLeftKnee]), 1e-6), "정답 다리의 무릎");
    net.Eval(1.4, 0.1, want);
    check(near(back.objs[1].joints[kRightKnee].value, dhRad(want[kRightKnee]), 1e-6), "신경망 다리의 무릎 (이름 앞에 모델 이름이 붙어도)");
    check(back.objs[0].pose.position.z > 0.8f && back.objs[0].pose.position.z < 1.0f, "골반 높이");
    check(w.LastError().empty(), "오류 없음");

    w.SetPaused(true);
    const double p = w.Phase();
    e.Step(0.1);
    check(near(w.Phase(), p), "멈추면 박자가 가지 않는다");
    w.SetSpeed(9);
    check(near(w.Speed(), 5.0) && w.SpeedLearned(), "속도 제한");
    w.SetSpeed(3);
    check(!w.SpeedLearned() && near(w.TruthSpeed(), 1.4), "안 배운 속도");

    // 조종: 앞으로, 돌기, 뒤로, 멈춤
    LegWalk d;
    d.SetTable(t);
    d.SetNet(net);
    d.SetModels("a", "b");
    d.SetStart(1, 1.5, 0);
    e.SetListener(&d);
    e.Step(0.01);
    check(near(d.NetDeg()[kLeftKnee], 0) && near(d.X(), 0), "입력이 없으면 곧게 서 있다");
    d.Drive(1, 0, false);
    for (int i = 0; i < 100; i++) e.Step(0.01);
    check(near(d.Velocity(), 1.4) && d.SpeedLearned() && d.X() > 1.1 && d.X() < 1.4 && near(d.Y(), 0), "앞으로 1.4 m/s");
    e.Step(0.01);
    check(near(back.objs[1].pose.position.x - back.objs[0].pose.position.x, 1.5, 1e-5), "두 로봇의 간격은 그대로");
    d.Drive(1, 0, true);
    for (int i = 0; i < 100; i++) e.Step(0.01);
    check(near(d.Velocity(), 5.0) && near(d.NetSpeed(), 5.0), "달리기 5 m/s");
    d.Drive(0, 1, false);
    for (int i = 0; i < 200; i++) e.Step(0.01);
    check(near(d.Velocity(), 0) && d.Yaw() > 3.5 && near(d.NetDeg()[kLeftKnee], 0), "멈추면 다시 곧게 서고, 왼쪽으로 돈다");
    const double x0 = d.X(), y0 = d.Y(), ph = d.Phase();
    d.Drive(-1, 0, true);
    for (int i = 0; i < 40; i++) e.Step(0.01);
    check((d.X() - x0) * cos(d.Yaw()) + (d.Y() - y0) * sin(d.Yaw()) < -0.2 && near(d.Velocity(), -1.4), "뒤로는 1.4 m/s");
    check(d.Phase() < ph || d.Phase() > ph + 0.4, "뒤로 걸으면 박자가 거꾸로 간다");
    e.SetListener(&w);

    const double straight[kJoints] = {0};
    check(near(LegWalk::PelvisHeight(straight), 0.95, 1e-9), "곧게 선 다리의 골반 높이");
    double bent[kJoints] = {0, 0, 60, 60, 0, 0, 0, 0, 60, 60, 0, 0};   // 허벅지만 60도 앞으로, 종아리와 발은 그대로
    check(near(LegWalk::PelvisHeight(bent), 0.03 + 0.21 + 0.42 + 0.08, 1e-9), "허벅지를 60도 들면 허벅지 높이가 절반");

    w.SetModels("a", "none");
    e.Step(0.01);
    check(!w.LastError().empty(), "없는 모델이면 이유를 알려 준다");
}

}  // namespace

int main() {
    testSmallNet();
    testTable();
    testTrained();
    testLearning();
    testWalk();
    if (g_fail == 0) printf("test_clegnet: 통과\n");
    return g_fail == 0 ? 0 : 1;
}
