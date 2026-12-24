// 다리 걷기: 엔진의 매 틱마다 걸음 박자를 진행하고, 신경망(LegNet)과 정답 표(LegTable)의 각도를 두 다리 로봇의 관절에 넣는다.
// 걷는 만큼 두 로봇을 앞으로 옮긴다 (Drive). 두 로봇은 처음 떨어진 간격을 지키며 똑같이 움직인다.
// 물리(균형, 힘)는 없다. 골반은 세운 채로, 가장 낮은 발바닥 점이 바닥(z = 0)에 닿는 높이에 둔다. 그래서 뛸 때 두 발이 뜨는 순간은 보이지 않는다.
#ifndef CORE_CSIMUL_LEGWALK_H
#define CORE_CSIMUL_LEGWALK_H

#include "CBase/String.h"
#include "CLegNet/LegNet.h"
#include "CSimul/Engine.h"

namespace simul {
namespace sim {

class LegWalk : public Listener {
public:
    LegWalk();

    // 엔진 안의 모델 이름. 관절 이름은 legnet::kJointNames 이고, 모델을 여럿 올려 앞에 "<모델>/" 이 붙어도 찾는다
    void SetModels(const String& truthModel, const String& netModel) { model_[0] = truthModel; model_[1] = netModel; }
    void SetStart(int which, double x, double y) { startX_[which] = x; startY_[which] = y; }   // 0 정답, 1 신경망의 처음 자리 (m)
    void SetTable(const legnet::LegTable& table) { table_ = table; }
    void SetNet(const legnet::LegNet& net) { net_ = net; }

    // 조종: fwd 1 앞으로 / 0 멈춤 / -1 뒤로, turn 1 왼쪽 / -1 오른쪽, run 이면 정한 속도 대신 kMaxSpeed 로.
    // 속도는 서서히 바뀐다. 뒤로 걷기는 배운 적이 없어서 앞으로 걷기를 거꾸로 돌리고, 항상 kMinSpeed 로 걷는다
    void Drive(int fwd, int turn, bool run) { fwd_ = fwd; turn_ = turn; run_ = run; }
    void SetInPlace(bool on) { inPlace_ = on; }   // 제자리 걷기: 정한 속도의 걸음을 옮겨 가지 않고 보여 준다 (자세 비교용)
    bool InPlace() const { return inPlace_; }
    double Velocity() const { return v_; }        // 지금 실제 속도 (m/s, 뒤로면 음수)
    double X() const { return x_; }               // 처음 자리에서 옮겨 간 거리 (m)
    double Y() const { return y_; }
    double Yaw() const { return yaw_; }

    void SetSpeed(double mps);              // 앞으로 걸을 때 낼 속도. kMinSpeed ~ kMaxSpeed 로 제한한다
    double Speed() const { return speed_; }
    double NetSpeed() const;                // 지금 신경망에 넣는 속도 (kMinSpeed ~ kMaxSpeed)
    void SetPhase(double phase);
    double Phase() const { return phase_; }
    void SetPaused(bool on) { paused_ = on; }
    bool Paused() const { return paused_; }
    void SetTimeScale(double s) { timeScale_ = s; }   // 1 = 실제 빠르기, 0.25 = 느리게 보기
    double TimeScale() const { return timeScale_; }

    bool SpeedLearned() const;              // 지금 신경망에 넣는 속도의 정답이 표에 있는가
    double TruthSpeed() const { return table_.NearestSpeed(NetSpeed()); }   // 정답 다리가 보여 주는 속도 (표에 없는 속도면 가장 가까운 것)
    const double* TruthDeg() const { return deg_[0]; }                   // 마지막 틱의 각도 (도)
    const double* NetDeg() const { return deg_[1]; }
    const String& LastError() const { return error_; }                   // 모델이나 관절을 찾지 못한 이유 (없으면 빈 문자열)

    static double kMinSpeed() { return 1.4; }
    static double kMaxSpeed() { return 5.0; }
    static double CycleSeconds(double speed);                // 한 주기 시간: 걷기 0.95 s (1.4 m/s) 와 뛰기 0.66 s (5 m/s) 사이를 잇는다
    static double PelvisHeight(const double deg[legnet::kJoints]);   // 가장 낮은 발바닥 점이 z = 0 에 닿는 골반 높이 (m)

    void OnTick(Engine& e, double time, double dt) override;

private:
    void move(double dt);
    void apply(Engine& e, int which);

    String model_[2];
    legnet::LegTable table_;
    legnet::LegNet net_;
    double startX_[2], startY_[2];
    double speed_, phase_, timeScale_;
    double v_, x_, y_, yaw_;
    int fwd_, turn_;
    bool run_, inPlace_, paused_;
    double deg_[2][legnet::kJoints];
    String error_;
};

}  // namespace sim
}  // namespace simul

#endif  // CORE_CSIMUL_LEGWALK_H
