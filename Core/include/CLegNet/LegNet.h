// 다리 신경망: (속도, 걸음 박자) -> 로봇 다리 관절 12개의 각도.  (Qt 와 엔진에 의존하지 않는다)
//
//   신경망 모양: 입력 3 -> 가운데 H 칸(tanh) -> 출력 12
//     입력  = (속도 - 3.2) / 1.8,  sin(2 pi 박자),  cos(2 pi 박자)
//     출력  = 관절 각도(도) / 30
//   박자는 0 ~ 1 이고 0 이 왼발이 땅에 닿는 순간이다. 학습은 tools/legnet/train.cpp 가 하고, 여기서는 가중치 파일을 읽어 계산만 한다.
//
//   관절 순서 (왼다리 6개, 오른다리 6개): 엉덩이 돌림(z), 벌림(x), 앞뒤(y), 무릎, 발목 앞뒤, 발목 좌우. 단위는 도.
//   부호: 엉덩이 앞뒤 + = 허벅지가 앞으로, 무릎 + = 굽힘, 발목 앞뒤 + = 발끝이 위로.
#ifndef CORE_CLEGNET_LEGNET_H
#define CORE_CLEGNET_LEGNET_H

#include "CBase/Array.h"
#include "CBase/String.h"

namespace simul {
namespace legnet {

const int kJoints = 12;
const int kLeftKnee = 3, kRightKnee = 9;
extern const char* const kJointNames[kJoints];   // URDF 의 관절 이름 (l_hip_yaw ... r_ankle_roll)

class LegNet {
public:
    LegNet() : hidden_(0) {}
    // 가중치 파일: 첫 줄 "3 H 12", 다음부터 숫자 하나씩 [가운데 층 (3+1) x H] [출력 층 (H+1) x 12]. 틀리면 false 와 이유 (이전 내용은 그대로)
    bool Parse(const String& text, String* error);
    bool Ready() const { return hidden_ > 0; }
    int Hidden() const { return hidden_; }
    int WeightCount() const { return static_cast<int>(w_.size()); }
    // 읽은 가중치가 없으면 false. hidden 을 주면 가운데 칸들의 값(-1 ~ 1)도 돌려준다 (그림용)
    bool Eval(double speed, double phase, double deg[kJoints], Array<double>* hidden = nullptr) const;

private:
    int hidden_;
    Array<double> w_;
};

// 정답 표 (Data/Object/legnet/truth.csv): 속도마다 한 주기를 같은 간격의 박자로 나눈 각도
class LegTable {
public:
    bool Parse(const String& csv, String* error);
    int SpeedCount() const { return static_cast<int>(sets_.size()); }
    double Speed(int i) const { return sets_[static_cast<size_t>(i)].speed; }
    double NearestSpeed(double speed) const;                              // 표가 비었으면 0
    bool Eval(double speed, double phase, double deg[kJoints]) const;    // 가장 가까운 속도의 표에서 박자 사이를 이어 읽는다

private:
    struct Set {
        double speed;
        Array<double> phase, deg;   // deg 는 줄 x 12
        Set() : speed(0) {}
    };
    int nearest(double speed) const;
    Array<Set> sets_;
};

// 한 주기 동안 신경망과 정답의 각도 차이 평균 (도, 절댓값). 계산할 수 없으면 -1
double AverageError(const LegNet& net, const LegTable& table, double speed);

}  // namespace legnet
}  // namespace simul

#endif  // CORE_CLEGNET_LEGNET_H
