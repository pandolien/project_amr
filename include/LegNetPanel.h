// 다리 신경망 창의 오른쪽 그림판: 넣는 것(속도, 박자) -> 신경망(가운데 칸) -> 나오는 것(관절 각도, 정답과 비교)을 위에서 아래로 보여 준다.
#ifndef LEGNETPANEL_H
#define LEGNETPANEL_H

#include <QWidget>

#include "CBase/Array.h"
#include "CLegNet/LegNet.h"

class LegNetPanel : public QWidget {
public:
    struct View {
        double speed, phase;                       // 신경망에 넣는 값
        bool learned, standing;                    // 배운 속도인가, 서 있는가
        double net[simul::legnet::kJoints];        // 도
        double truth[simul::legnet::kJoints];
        double error;                              // 한 주기 평균 차이 (도). 배운 속도일 때만 뜻이 있다
        simul::Array<double> hidden;               // 가운데 칸 (-1 ~ 1)
        View() : speed(1.4), phase(0), learned(true), standing(false), error(0) {
            for (int k = 0; k < simul::legnet::kJoints; k++) net[k] = truth[k] = 0;
        }
    };
    explicit LegNetPanel(QWidget* parent = nullptr) : QWidget(parent) { setMinimumSize(340, 470); }
    void Show(const View& v) { v_ = v; update(); }

protected:
    void paintEvent(QPaintEvent* e) override;

private:
    View v_;
};

#endif  // LEGNETPANEL_H
