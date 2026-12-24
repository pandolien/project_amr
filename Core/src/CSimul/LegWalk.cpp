#include "CSimul/LegWalk.h"

#include "3d/Units.h"
#include "CBase/Math.h"

namespace simul {
namespace sim {

using legnet::kJoints;
using legnet::kJointNames;

namespace {

// 다리 치수 (m). tools/legnet/make_legs_urdf.py 와 같아야 한다
const double kHipDown = 0.03, kThigh = 0.42, kShin = 0.42, kSoleDown = 0.08, kHeel = -0.06, kToe = 0.16, kHalfFoot = 0.045;

const double kAccel = 5.0;      // m/s^2
const double kTurnRate = 1.8;   // rad/s

struct P3 { double x, y, z; };
void rotX(P3* p, double a) { const double c = Cos(a), s = Sin(a), y = p->y; p->y = c * y - s * p->z; p->z = s * y + c * p->z; }
void rotY(P3* p, double a) { const double c = Cos(a), s = Sin(a), x = p->x; p->x = c * x + s * p->z; p->z = -s * x + c * p->z; }

// 발 좌표의 점이 골반에서 얼마나 아래인가 (골반 돌림(yaw)은 높이를 바꾸지 않으므로 뺀다)
double heightOf(const double* q, P3 p) {
    rotX(&p, dhRad(q[5]));
    rotY(&p, -dhRad(q[4]));
    p.z -= kShin;
    rotY(&p, dhRad(q[3]));
    p.z -= kThigh;
    rotY(&p, -dhRad(q[2]));
    rotX(&p, dhRad(q[1]));
    return p.z - kHipDown;
}

// 이름이 name 이거나 "<모델>/name" 인 관절
String findJoint(const ObjectInfo& info, const char* name) {
    const String want(name), tail = "/" + want;
    for (size_t i = 0; i < info.joints.size(); i++) {
        const String& n = info.joints[i].name;
        if (n == want || (n.size() > tail.size() && n.substr(n.size() - tail.size()) == tail)) return n;
    }
    return String();
}

}  // namespace

LegWalk::LegWalk() : speed_(kMinSpeed()), phase_(0), timeScale_(1), v_(0), x_(0), y_(0), yaw_(0), fwd_(0), turn_(0), run_(false), inPlace_(false), paused_(false) {
    for (int w = 0; w < 2; w++) {
        startX_[w] = startY_[w] = 0;
        for (int k = 0; k < kJoints; k++) deg_[w][k] = 0;
    }
}

void LegWalk::SetSpeed(double v) { speed_ = v < kMinSpeed() ? kMinSpeed() : (v > kMaxSpeed() ? kMaxSpeed() : v); }
void LegWalk::SetPhase(double p) { phase_ = p - Floor(p); }
double LegWalk::NetSpeed() const {
    const double v = inPlace_ ? speed_ : Abs(v_);
    return v < kMinSpeed() ? kMinSpeed() : v;
}
bool LegWalk::SpeedLearned() const { return Abs(TruthSpeed() - NetSpeed()) < 1e-6; }
double LegWalk::CycleSeconds(double v) { return 0.95 + (0.66 - 0.95) * (v - 1.4) / (5.0 - 1.4); }

double LegWalk::PelvisHeight(const double deg[kJoints]) {
    double low = 0;
    for (int leg = 0; leg < 2; leg++)
        for (int c = 0; c < 4; c++) {
            const P3 p = {(c & 1) ? kToe : kHeel, (c & 2) ? kHalfFoot : -kHalfFoot, -kSoleDown};
            const double z = heightOf(deg + leg * 6, p);
            if (z < low) low = z;
        }
    return -low;
}

void LegWalk::move(double dt) {
    if (inPlace_) {
        v_ = 0;
        SetPhase(phase_ + dt / CycleSeconds(NetSpeed()));
        return;
    }
    const double want = fwd_ > 0 ? (run_ ? kMaxSpeed() : speed_) : (fwd_ < 0 ? -kMinSpeed() : 0.0);
    const double step = kAccel * dt;
    v_ = Abs(want - v_) <= step ? want : v_ + (want > v_ ? step : -step);
    yaw_ += turn_ * kTurnRate * dt;
    x_ += v_ * Cos(yaw_) * dt;
    y_ += v_ * Sin(yaw_) * dt;
    if (v_ != 0) SetPhase(phase_ + (v_ > 0 ? dt : -dt) / CycleSeconds(NetSpeed()));
}

void LegWalk::OnTick(Engine& e, double, double dt) {
    if (!paused_) move(dt * timeScale_);
    // 걷기보다 느리면(출발, 멈춤) 곧게 선 자세(모든 각도 0) 쪽으로 줄인다. 걸음 폭도 같은 비율로 줄어 발이 덜 미끄러진다
    const double amount = inPlace_ || Abs(v_) >= kMinSpeed() ? 1.0 : Abs(v_) / kMinSpeed();
    error_.clear();
    const bool have[2] = {table_.Eval(NetSpeed(), phase_, deg_[0]), net_.Eval(NetSpeed(), phase_, deg_[1])};
    for (int w = 0; w < 2; w++) {
        if (!have[w]) continue;
        for (int k = 0; k < kJoints; k++) deg_[w][k] *= amount;
        apply(e, w);
    }
}

void LegWalk::apply(Engine& e, int which) {
    const Handle h = e.Find(model_[which]);
    ObjectInfo info;
    if (!e.Info(h, &info)) {
        error_ = "모델 '" + model_[which] + "' 이 없습니다";
        return;
    }
    for (int k = 0; k < kJoints; k++) {
        const String joint = findJoint(info, kJointNames[k]);
        String why;
        if (joint.empty()) error_ = String("관절 '") + kJointNames[k] + "' 이 없습니다";
        else if (!e.SetJoint(h, joint, dhRad(deg_[which][k]), &why)) error_ = why;
    }
    const dhVector at(static_cast<float>(startX_[which] + x_), static_cast<float>(startY_[which] + y_), static_cast<float>(PelvisHeight(deg_[which])));
    e.SetPose(h, dhPose(at, dhQuat::FromAxisAngle(static_cast<float>(yaw_), dhVector(0, 0, 1))));
}

}  // namespace sim
}  // namespace simul
