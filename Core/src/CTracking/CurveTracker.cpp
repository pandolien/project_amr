#include "CTracking/CurveTracker.h"

#include <math.h>

#include "CBase/Math.h"
#include "CKinematics/IK.h"

namespace simul {
namespace tracking {

namespace {
const int kPathSteps = 240;        // 역기구학 표의 칸 수
const double kTick = 1.0 / CurveTracker::kTicksPerSecond;
const double kSettle = 0.3;        // 목표가 멈춘 뒤 더 지켜보는 시간 (s)
const double kDampingRatio = 0.8;
const double kReachTolerance = 1e-4;  // 역기구학이 이보다 가까우면 닿은 것으로 본다 (m)
const double kMaxJointJump = 0.5;     // 표의 이웃한 칸 사이 관절 변화가 이보다 크면 (rad, m) 자세가 뒤집힌 것이다

// 링크에서 루트까지 거슬러 올라가며 만나는 관절 번호 (링크 쪽부터)
Array<int> jointChain(const urdf::Robot& robot, int link) {
    Array<int> chain;
    while (link >= 0) {
        int up = -1;
        for (size_t j = 0; j < robot.joints.size(); j++)
            if (robot.JointChild(j) == link) { up = static_cast<int>(j); break; }
        if (up < 0) break;
        chain.push_back(up);
        link = robot.JointParent(static_cast<size_t>(up));
    }
    return chain;
}

dhVector originOf(const dhMat& m) { return dhVector(m.v[12], m.v[13], m.v[14]); }

double pointSegment(const dhVector& p, const dhVector& a, const dhVector& b) {
    const double d[3] = {static_cast<double>(b.x) - a.x, static_cast<double>(b.y) - a.y, static_cast<double>(b.z) - a.z};
    const double e[3] = {static_cast<double>(p.x) - a.x, static_cast<double>(p.y) - a.y, static_cast<double>(p.z) - a.z};
    const double len2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    double u = len2 > 0.0 ? (d[0] * e[0] + d[1] * e[1] + d[2] * e[2]) / len2 : 0.0;
    u = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
    double sum = 0.0;
    for (int i = 0; i < 3; i++) sum += (e[i] - u * d[i]) * (e[i] - u * d[i]);
    return sqrt(sum);
}

bool fail(String* error, const String& message) {
    if (error) *error = message;
    return false;
}
}  // namespace

int DefaultToolLink(const urdf::Robot& robot) {
    int best = -1, bestCount = 0;
    size_t bestDepth = 0;
    for (size_t l = 0; l < robot.links.size(); l++) {
        const Array<int> chain = jointChain(robot, static_cast<int>(l));
        int count = 0;
        for (size_t i = 0; i < chain.size(); i++) {
            const urdf::Joint& j = robot.joints[static_cast<size_t>(chain[i])];
            if (j.IsAngular() && !j.hasMimic) count++;
        }
        if (count > bestCount || (count == bestCount && count > 0 && chain.size() < bestDepth)) {
            best = static_cast<int>(l);
            bestCount = count;
            bestDepth = chain.size();
        }
    }
    return best;
}

Array<dhVector> DefaultCurvePoints(const urdf::Robot& robot, const urdf::JointValues& q, int toolLink) {
    // 첫 구동 관절 뒤의 길이가 1.4 m 인 팔(Data/Object/samples/arm.urdf)에서 정한 점을 팔 길이에 비례해 키우거나 줄인다
    static const float kPoints[6][3] = {{0.60f, -0.45f, 0.35f}, {0.78f, -0.25f, 0.65f}, {0.62f, -0.05f, 0.85f},
                                        {0.80f, 0.15f, 0.55f},  {0.62f, 0.32f, 0.35f},  {0.50f, 0.45f, 0.70f}};
    Array<dhVector> out;
    if (toolLink < 0 || static_cast<size_t>(toolLink) >= robot.links.size()) return out;
    const Array<int> chain = jointChain(robot, toolLink);
    double length = 0.0, sum = 0.0;
    int base = -1;
    for (size_t i = 0; i < chain.size(); i++) {
        const urdf::Joint& j = robot.joints[static_cast<size_t>(chain[i])];
        if (j.IsMovable()) {
            base = robot.JointParent(static_cast<size_t>(chain[i]));
            length = sum;   // 이 관절 자신의 origin 은 받침대 쪽이라 팔 길이에 넣지 않는다
        }
        sum += originOf(j.origin).Norm();
    }
    if (base < 0 || !(length > 0.0)) return out;
    const dhMat frame = robot.LinkTransforms(q)[static_cast<size_t>(base)];
    const float k = static_cast<float>(length / 1.4);
    for (int i = 0; i < 6; i++) out.push_back(frame * dhVector(kPoints[i][0] * k, kPoints[i][1] * k, kPoints[i][2] * k));
    return out;
}

CurveTracker::CurveTracker()
    : tool_(-1), peak_(0), rampTime_(0), duration_(0), carry_(0), errorSum_(0), tick_(0), endTick_(0), ready_(false), cruiseSeen_(false) {}

dhVector CurveTracker::tip(const urdf::JointValues& q) const { return originOf(model_.LinkTransforms(q)[static_cast<size_t>(tool_)]); }

bool CurveTracker::solvePath(const urdf::JointValues& current, String* error) {
    kinematics::IkOptions opt;
    opt.positionTolerance = 3e-6;   // 표를 두 번 미분하므로 뷰어에서 끌 때보다 정밀하게 푼다
    const double length = path_.Length(), ds = length / kPathSteps;
    dhMat target;

    // 시작 자세: 여러 자세에서 풀어 보고 링크들이 가장 높이 있는 해(팔꿈치가 위)를 고른다. 바닥이나 받침대로 접히는 해를 피하려는 것이다.
    const dhVector start = path_.PositionAtDistance(0.0);
    target.Hmatrix(start.x, start.y, start.z, 0, 0, 0);
    urdf::JointValues q = current;
    double bestHeight = -1e30;
    unsigned seed = 1u;
    for (int trial = 0; trial < 24; trial++) {
        urdf::JointValues guess = current;
        for (size_t i = 0; trial > 0 && i < axes_.size(); i++) {
            const urdf::Joint& j = model_.joints[static_cast<size_t>(model_.FindJoint(axes_[i].name))];
            seed = seed * 1664525u + 1013904223u;
            const double u = static_cast<double>((seed >> 8) & 0xFFFF) / 65536.0;
            const double lo = j.hasLimit ? static_cast<double>(j.lower) : -dhPI, hi = j.hasLimit ? static_cast<double>(j.upper) : dhPI;
            guess[axes_[i].name] = static_cast<float>(lo + (hi - lo) * u);
        }
        const kinematics::IkResult r = kinematics::SolveIk(model_, guess, tool_, target, opt);
        if (r.positionError > kReachTolerance) continue;
        const Array<dhMat> t = model_.LinkTransforms(r.q);
        double height = 0.0;
        for (size_t l = 0; l < t.size(); l++) height += static_cast<double>(t[l].v[14]);
        if (height > bestHeight + 1e-3) {
            bestHeight = height;
            q = r.q;
        }
    }
    if (bestHeight < -1e29) return fail(error, "팔 끝이 곡선의 시작점에 닿지 못합니다. 점을 팔에 더 가깝게 옮겨 주세요.");
    // 팔 끝 위치에 영향이 없는 관절(손목 비틀기 등)은 지금 값을 그대로 둔다
    for (size_t i = 0; i < axes_.size(); i++) {
        urdf::JointValues keep = q;
        const urdf::JointValues::const_iterator it = current.find(axes_[i].name);
        keep[axes_[i].name] = it == current.end() ? 0.0f : it->second;
        if (tip(keep).Norm(start) <= kReachTolerance) q = keep;
    }

    for (int k = 0; k <= kPathSteps; k++) {
        const dhVector p = path_.PositionAtDistance(ds * k);
        target.Hmatrix(p.x, p.y, p.z, 0, 0, 0);
        const urdf::JointValues before = q;
        const kinematics::IkResult r = kinematics::SolveIk(model_, q, tool_, target, opt);
        if (r.positionError > kReachTolerance)
            return fail(error, Format("팔 끝이 곡선의 %.2f m 지점 (%.2f, %.2f, %.2f)에 닿지 못합니다.", ds * k, static_cast<double>(p.x),
                                      static_cast<double>(p.y), static_cast<double>(p.z)));
        q = r.q;
        for (size_t i = 0; i < axes_.size(); i++) {
            const String& n = axes_[i].name;
            const double v = static_cast<double>(model_.EffectiveJointValue(q, model_.FindJoint(n)));
            const double was = static_cast<double>(model_.EffectiveJointValue(before, model_.FindJoint(n)));
            if (k > 0 && Abs(v - was) > kMaxJointJump)
                return fail(error, Format("곡선의 %.2f m 지점에서 관절 %s 이 갑자기 튑니다. 점을 받침대나 다 편 자세에서 떨어뜨려 주세요.", ds * k, n.c_str()));
            axes_[i].q.push_back(v);
        }
        if (k == 0) q0_ = q;
    }
    for (size_t i = 0; i < axes_.size(); i++) {
        Axis& a = axes_[i];
        for (int k = 0; k <= kPathSteps; k++) {
            const size_t c = static_cast<size_t>(k < 1 ? 1 : (k > kPathSteps - 1 ? kPathSteps - 1 : k));   // 양 끝은 이웃 칸의 값
            a.dq.push_back((a.q[c + 1] - a.q[c - 1]) / (2.0 * ds));
            a.ddq.push_back((a.q[c + 1] - 2.0 * a.q[c] + a.q[c - 1]) / (ds * ds));
        }
    }
    return true;
}

bool CurveTracker::Setup(const urdf::Robot& robot, const urdf::JointValues& current, int toolLink, const Array<dhVector>& points,
                         const TrackSettings& s, String* error) {
    ready_ = false;
    samples_.clear();
    stats_ = TrackStats();
    axes_.clear();
    pathPoints_.clear();
    tick_ = endTick_ = 0;
    carry_ = errorSum_ = 0.0;
    cruiseSeen_ = false;
    if (toolLink < 0 || static_cast<size_t>(toolLink) >= robot.links.size()) return fail(error, "팔 끝으로 쓸 링크가 없습니다.");
    if (!(s.speed > 0.0 && s.speed < 1e3) || !(s.accel > 0.0 && s.accel < 1e4) || !(s.payload >= 0.0 && s.payload < 1e4) ||
        !(s.stiffness > 0.0 && s.stiffness <= 100.0))
        return fail(error, "속도와 가속도는 0 보다 크고, 물건 무게는 0 이상, 고치는 빠르기는 0 초과 100 이하여야 합니다.");
    if (!path_.Build(points, error)) return false;
    model_ = robot;
    settings_ = s;
    tool_ = toolLink;

    const Array<int> act = model_.ActuatedJoints();
    for (size_t i = 0; i < act.size(); i++) {
        const urdf::Joint& j = model_.joints[static_cast<size_t>(act[i])];
        Axis a;
        a.name = j.name;
        a.kp = a.kd = 0.0;
        a.effort = j.hasLimit ? static_cast<double>(j.effort) : 0.0;
        a.velocity = j.hasLimit ? static_cast<double>(j.velocity) : 0.0;
        axes_.push_back(a);
    }
    if (!solvePath(current, error)) return false;

    const dynamics::MassMatrix m = dynamics::ComputeMassMatrix(model_, q0_);
    for (size_t i = 0; i < axes_.size() && i < m.n(); i++) {
        axes_[i].kp = m.At(i, i) * s.stiffness * s.stiffness;
        axes_[i].kd = 2.0 * kDampingRatio * m.At(i, i) * s.stiffness;
    }
    for (int k = 0; k <= 4 * kPathSteps; k++) pathPoints_.push_back(path_.PositionAtDistance(path_.Length() * k / (4 * kPathSteps)));

    // 사다리꼴 속도: 곡선이 짧으면 목표 속도에 닿기 전에 줄이기 시작한다
    const double length = path_.Length();
    peak_ = Min(s.speed, sqrt(s.accel * length));
    rampTime_ = peak_ / s.accel;
    duration_ = 2.0 * rampTime_ + (length - peak_ * rampTime_) / peak_;
    endTick_ = static_cast<long>(ceil((duration_ + kSettle) * kTicksPerSecond));

    urdf::Robot real = model_;
    if (s.payload > 0.0) {
        real.links[static_cast<size_t>(tool_)].inertial.mass += static_cast<float>(s.payload);
        real.links[static_cast<size_t>(tool_)].hasInertial = true;
    }
    sim_.Reset(real, q0_);
    sim_.SetGravity(s.gravity);
    ready_ = true;
    return true;
}

void CurveTracker::reference(double t, double* s, double* v, double* a) const {
    const double length = path_.Length(), acc = settings_.accel;
    if (t >= duration_) {
        *s = length;
        *v = *a = 0.0;
    } else if (t < rampTime_) {
        *s = 0.5 * acc * t * t;
        *v = acc * t;
        *a = acc;
    } else if (t <= duration_ - rampTime_) {
        *s = 0.5 * peak_ * rampTime_ + peak_ * (t - rampTime_);
        *v = peak_;
        *a = 0.0;
    } else {
        const double left = duration_ - t;
        *s = length - 0.5 * acc * left * left;
        *v = acc * left;
        *a = -acc;
    }
}

double CurveTracker::at(const Array<double>& table, double s) const {
    const double x = s / path_.Length() * kPathSteps;
    if (!(x > 0.0)) return table[0];
    const size_t i = static_cast<size_t>(x);
    if (i >= static_cast<size_t>(kPathSteps)) return table[static_cast<size_t>(kPathSteps)];
    return table[i] + (table[i + 1] - table[i]) * (x - static_cast<double>(i));
}

double CurveTracker::distanceToPath(const dhVector& p, double s) const {
    // 목표점 앞뒤로 곡선 길이의 15% 안에서만 찾는다 (곡선이 자기 옆을 지나갈 때 다른 가닥에 붙지 않게)
    const int n = 4 * kPathSteps;
    const int mid = static_cast<int>(s / path_.Length() * n), w = n * 15 / 100;
    double best = 1e30;
    for (int i = mid - w < 0 ? 0 : mid - w; i < n && i <= mid + w; i++)
        best = Min(best, pointSegment(p, pathPoints_[static_cast<size_t>(i)], pathPoints_[static_cast<size_t>(i + 1)]));
    return best;
}

dhVector CurveTracker::Target() const {
    double s = 0, v = 0, a = 0;
    if (!ready_) return dhVector(0, 0, 0);
    reference(Time(), &s, &v, &a);
    return path_.PositionAtDistance(s);
}

urdf::JointValues CurveTracker::Values() const { return ready_ ? sim_.Values() : urdf::JointValues(); }

void CurveTracker::Step(double dt) {
    if (!(dt > 0.0)) return;
    carry_ += dt;
    while (carry_ >= kTick - 1e-12 && !Done()) {
        carry_ -= kTick;
        tick();
    }
    if (Done()) carry_ = 0.0;
}

void CurveTracker::tick() {
    double s = 0, v = 0, a = 0;
    reference(Time(), &s, &v, &a);
    const urdf::JointValues q = sim_.Values();
    const dynamics::JointTorques qd = sim_.Velocities();
    urdf::JointValues qr;
    dynamics::JointTorques qdr, qddr, none, tau;
    for (size_t i = 0; i < axes_.size(); i++) {
        const Axis& x = axes_[i];
        const double slope = at(x.dq, s);
        qr[x.name] = static_cast<float>(at(x.q, s));
        qdr[x.name] = slope * v;
        qddr[x.name] = at(x.ddq, s) * v * v + slope * a;
        if (x.velocity > 0.0) stats_.peakVelocityRatio = Max(stats_.peakVelocityRatio, Abs(slope * v) / x.velocity);
    }
    const dynamics::JointTorques base = settings_.mode == kFeedforward ? dynamics::InverseDynamics(model_, qr, qdr, qddr, settings_.gravity)
                                                                       : dynamics::InverseDynamics(model_, q, none, none, settings_.gravity);
    for (size_t i = 0; i < axes_.size(); i++) {
        const Axis& x = axes_[i];
        double u = base.at(x.name) + x.kp * (at(x.q, s) - static_cast<double>(q.at(x.name))) + x.kd * (qdr[x.name] - qd.at(x.name));
        if (x.effort > 0.0) {
            u = u > x.effort ? x.effort : (u < -x.effort ? -x.effort : u);
            stats_.peakTorqueRatio = Max(stats_.peakTorqueRatio, Abs(u) / x.effort);
        }
        tau[x.name] = u;
    }
    const dhVector before = samples_.empty() ? tip(q) : samples_.back().tip;
    sim_.SetTorques(tau);
    sim_.Step(kTick);
    tick_++;

    double vNext = 0, aNext = 0;
    reference(Time(), &s, &vNext, &aNext);
    TrackSample r;
    r.time = Time();
    r.distance = s;
    r.tip = tip(sim_.Values());
    r.error = distanceToPath(r.tip, s);
    r.lag = r.tip.Norm(path_.PositionAtDistance(s));
    r.speed = r.tip.Norm(before) / kTick;
    samples_.push_back(r);
    stats_.maxError = Max(stats_.maxError, r.error);
    errorSum_ += r.error * r.error;
    stats_.rmsError = sqrt(errorSum_ / static_cast<double>(samples_.size()));
    if (r.time > rampTime_ && r.time < duration_ - rampTime_) {
        stats_.minSpeed = cruiseSeen_ ? Min(stats_.minSpeed, r.speed) : r.speed;
        stats_.maxSpeed = cruiseSeen_ ? Max(stats_.maxSpeed, r.speed) : r.speed;
        cruiseSeen_ = true;
    }
}

}  // namespace tracking
}  // namespace simul
