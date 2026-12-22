#ifndef CORE_CTRACKING_CURVETRACKER_H
#define CORE_CTRACKING_CURVETRACKER_H

#include "CBase/Array.h"
#include "CBase/String.h"
#include "CDynamics/Dynamics.h"
#include "CSpline/CubicSpline.h"
#include "CURDF/Urdf.h"

// 로봇팔 곡선 추종 시험: 팔 끝(도구 링크의 원점)이 3차원 곡선을 등속으로 따라가게 하고, 얼마나 벗어나는지 잰다.
//
// 한 틱(kTick = 1/500 초)의 순서:
//   1. 목표점을 곡선을 따라 잰 거리 s 기준으로 옮긴다 (출발과 도착에서만 일정한 가속도로 빨라지고 느려진다).
//   2. 목표 관절 값 q(s), 속도 q'(s)*v, 가속도 q''(s)*v^2 + q'(s)*a 를 미리 풀어 둔 역기구학 표에서 읽는다.
//   3. 모터 토크를 정한다 (ControlMode). 토크는 URDF 의 effort 한계로 자른다.
//   4. dynamics::Simulator 가 그 토크로 관절을 실제로 움직인다. 팔 끝의 위치와 속도를 기록한다.
//
// 한계: 팔 끝의 위치만 맞춘다 (방향은 맞추지 않는다). 센서 잡음, 모터 지연, 충돌 반응은 없다. 관절 속도 한계는 지키지 않고 넘었는지만 알려 준다.
// 단위: m, s, rad, kg, N·m. 곡선과 결과 위치는 루트 링크 좌표계.
namespace simul {
namespace tracking {

enum ControlMode {
    kFeedback = 0,     // 지금 자세의 중력만 받치고, 관절 오차가 생기면 고친다 (중력 보상 + PD)
    kFeedforward = 1   // 목표 움직임에 필요한 토크를 역동역학으로 미리 계산하고, 남은 오차만 고친다 (역동역학 + PD)
};

struct TrackSettings {
    double speed;       // 곡선 위 목표 속도 (m/s)
    double accel;       // 출발/도착 가속도 (m/s^2)
    ControlMode mode;
    double payload;     // 도구 링크에 더해지는 질량 (kg). 제어기는 이 무게를 모른다
    double stiffness;   // 오차를 고치는 빠르기 (rad/s). 관절마다 Kp = 관성 * w^2, Kd = 2 * 0.8 * 관성 * w
    dynamics::Gravity gravity;
    TrackSettings() : speed(0.6), accel(4.0), mode(kFeedback), payload(0.0), stiffness(15.0) {}
};

struct TrackSample {
    double time;       // s
    double distance;   // 목표점이 곡선을 따라 간 거리 (m)
    dhVector tip;      // 팔 끝의 실제 위치
    double error;      // 팔 끝에서 곡선까지의 가장 가까운 거리 (m)
    double lag;        // 팔 끝에서 목표점까지의 거리 (m). 곡선 위에 있어도 늦거나 앞서면 커진다
    double speed;      // 팔 끝의 실제 속도 (m/s)
};

struct TrackStats {
    double maxError, rmsError;       // m
    double minSpeed, maxSpeed;       // 목표가 등속인 구간에서 팔 끝의 속도 (m/s). 등속 구간이 없으면 둘 다 0
    double peakTorqueRatio;          // 낸 토크 / effort 한계의 최댓값 (1 이면 한계에 닿았다)
    double peakVelocityRatio;        // 목표 관절 속도 / velocity 한계의 최댓값 (1 을 넘으면 실제 로봇은 이 속도로 못 간다)
    TrackStats() : maxError(0), rmsError(0), minSpeed(0), maxSpeed(0), peakTorqueRatio(0), peakVelocityRatio(0) {}
};

// 팔 끝으로 쓸 만한 링크: 회전 관절을 가장 많이 거치는 링크 (같으면 뿌리에 가까운 것). 움직이는 링크가 없으면 -1.
int DefaultToolLink(const urdf::Robot& robot);
// 팔 길이에 맞춘 시험 곡선의 점 6개 (루트 링크 좌표계)
Array<dhVector> DefaultCurvePoints(const urdf::Robot& robot, const urdf::JointValues& q, int toolLink);

class CurveTracker {
public:
    static const int kTicksPerSecond = 500;

    CurveTracker();
    // 곡선을 만들고 곡선 전체의 역기구학을 미리 푼 뒤, 곡선의 시작점에 팔을 세운다. 닿지 못하는 곳이 있으면 false 와 이유.
    bool Setup(const urdf::Robot& robot, const urdf::JointValues& current, int toolLink, const Array<dhVector>& points,
               const TrackSettings& settings, String* error = nullptr);
    bool Ready() const { return ready_; }
    bool Done() const { return !ready_ || tick_ >= endTick_; }
    // dt 초만큼 진행한다. 틱보다 작은 나머지는 다음에 이어진다.
    void Step(double dt);
    void Run() { while (!Done()) tick(); }   // 끝까지

    double Time() const { return static_cast<double>(tick_) / kTicksPerSecond; }
    double Duration() const { return duration_; }         // 목표점이 끝에 닿는 시간 (s)
    const TrackSettings& Settings() const { return settings_; }
    const spline::CubicSpline& Path() const { return path_; }
    dhVector Target() const;                               // 지금 목표점
    urdf::JointValues Values() const;                      // 지금 관절 값
    const Array<TrackSample>& Samples() const { return samples_; }
    const TrackStats& Stats() const { return stats_; }

private:
    struct Axis {
        String name;
        double kp, kd, effort, velocity;   // effort, velocity 가 0 이면 한계 없음
        Array<double> q, dq, ddq;          // 곡선 거리 표: 관절 값, dq/ds, d2q/ds2
    };
    bool solvePath(const urdf::JointValues& current, String* error);
    void tick();
    void reference(double t, double* s, double* v, double* a) const;
    double at(const Array<double>& table, double s) const;
    dhVector tip(const urdf::JointValues& q) const;
    double distanceToPath(const dhVector& p, double s) const;

    urdf::Robot model_;      // 제어기가 아는 로봇 (물건 무게를 모른다)
    urdf::JointValues q0_;   // 곡선 시작 자세
    int tool_;
    TrackSettings settings_;
    spline::CubicSpline path_;
    Array<dhVector> pathPoints_;
    Array<Axis> axes_;
    dynamics::Simulator sim_;   // 실제로 움직이는 로봇 (물건 포함)
    Array<TrackSample> samples_;
    TrackStats stats_;
    double peak_, rampTime_, duration_, carry_, errorSum_;
    long tick_, endTick_;
    bool ready_, cruiseSeen_;
};

}  // namespace tracking
}  // namespace simul

#endif  // CORE_CTRACKING_CURVETRACKER_H
