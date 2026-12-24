// 다리 신경망 보기 창 (simul_main --legnet): 정답 다리(회색)와 신경망 다리(파랑/주황)를 키로 함께 몰고 다닌다.
#ifndef LEGNETWINDOW_H
#define LEGNETWINDOW_H

#include <QImage>
#include <QLabel>
#include <QSlider>
#include <QWidget>

#include "CLegNet/LegNet.h"
#include "CSimul/Engine.h"
#include "CSimul/LegWalk.h"
#include "CoreQt/SimulRunner.h"
#include "CoreQt/SimulView.h"
#include "LegNetPanel.h"

class LegNetWindow : public QWidget {
public:
    explicit LegNetWindow(QWidget* parent = nullptr);
    ~LegNetWindow() override;

    bool Load(const QString& dir, QString* error);   // dir = Data/Object/legnet
    void Start();
    void SetSpeed(double mps);
    void SelectNet(int index);                       // 0 ~ 2 (시작 가중치만 바꿔 따로 학습한 것들)
    void HoldPhase(double phase);                    // 제자리 걷기의 이 박자에서 멈춰 둔다
    simul::sim::LegWalk& Walk() { return walk_; }
    void SetStage(int stage);                        // 배운 정도: 0(배우기 전) ~ kStages-1(다 배움)
    void WalkInPlace(double mps);                    // 이 속도로 제자리에서 걷는다
    QImage Grab();                                   // 창 전체 그림
    static const int kStages = 8;

protected:
    void resizeEvent(QResizeEvent* e) override;
    bool eventFilter(QObject* obj, QEvent* e) override;   // 이동 키(누르고 있는 동안)

private:
    void onTick();
    void refreshText();
    void drive();
    void useNet();
    void layoutAll();
    void addKey(int key, void (LegNetWindow::*fn)());
    void faster() { SetSpeed(walk_.Speed() + 0.1); }
    void slower() { SetSpeed(walk_.Speed() - 0.1); }
    void net1() { SelectNet(0); }
    void net2() { SelectNet(1); }
    void net3() { SelectNet(2); }
    void togglePause();
    void toggleSlow();
    void toggleInPlace();

    static const int kNets = 3;
    SimulView* view_;
    ViewerBackend backend_;
    simul::sim::Engine engine_;
    simul::sim::LegWalk walk_;
    SimulRunner* runner_;
    simul::legnet::LegTable table_;
    simul::legnet::LegNet nets_[kNets][kStages];
    int net_, stage_;
    double error_, errorSpeed_;                      // 한 주기 평균 차이와 그것을 잰 속도 (-1 이면 다시 잰다)
    bool held_[5];                                   // 앞, 뒤, 왼쪽, 오른쪽, 달리기
    double camX_, camY_;                             // 카메라가 따라간 자리
    QWidget* side_;                                  // 오른쪽 판 (그림, 배운 정도, 단추)
    LegNetPanel* panel_;
    QSlider* stageSlider_;
    QLabel* stageText_;
    QLabel* keys_;
};

// 창을 띄우고 끝날 때까지 돈다. phase >= 0 이면 그 박자에서 멈춰 시작한다. shot 이 비어 있지 않으면 화면을 저장하고 끝낸다
int RunLegNetWindow(const QString& dir, double speed, int net, double phase, const QString& shot, const QSize& size);

#endif  // LEGNETWINDOW_H
