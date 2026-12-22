#ifndef CORECQT_CURVETRACKPANEL_H
#define CORECQT_CURVETRACKPANEL_H

#include <QColor>
#include <QElapsedTimer>
#include <QString>
#include <QWidget>

#include "CBase/Array.h"
#include "CTracking/CurveTracker.h"

class ModelViewer;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTableWidget;
class QTimer;

// 곡선 위 거리에 따른 값을 여러 번의 시험끼리 겹쳐 그리는 그래프 (QPainter 만 쓴다)
class TrackPlot : public QWidget {
    Q_OBJECT
public:
    struct Series {
        QColor color;
        simul::Array<QPointF> points;   // x = 곡선 위 거리 (m), y = 값
    };
    explicit TrackPlot(const QString& title, QWidget* parent = nullptr);
    void SetSeries(const simul::Array<Series>& series, double xMax, double reference);   // reference: 점선으로 그릴 목표 값 (0 이면 없음)
    QSize sizeHint() const override { return QSize(340, 150); }

protected:
    void paintEvent(QPaintEvent* e) override;

private:
    QString title_;
    simul::Array<Series> series_;
    double xMax_, reference_;
};

// 로봇팔 곡선 추종 시험 (CTracking/CurveTracker): 곡선의 점, 속도, 제어 방법, 물건 무게를 정하고 실행하면
// 뷰어의 로봇이 곡선을 따라 움직이고, 곡선과 팔 끝의 자취가 3D 화면에, 벗어난 거리와 속도가 그래프에 나온다.
// 최근 시험 몇 개의 자취를 색을 바꿔 가며 남겨 두어 서로 비교한다.
class CurveTrackPanel : public QWidget {
    Q_OBJECT
public:
    explicit CurveTrackPanel(ModelViewer* viewer, QWidget* parent = nullptr);

    void SetInputs(double speed, simul::tracking::ControlMode mode, double payload);
    void SetGravity(const simul::dynamics::Gravity& g) { gravity_ = g; }
    bool Start(QString* error = nullptr);   // 지금 입력으로 새 시험을 시작한다
    void Finish();                          // 남은 부분을 화면 갱신 없이 끝까지 진행한다 (확인용)
    bool Running() const;
    void SetPreviewVisible(bool on);        // 곡선과 자취를 3D 화면에 보일지 (패널을 닫으면 끈다)
    const simul::tracking::CurveTracker& Tracker() const { return tracker_; }

signals:
    void started();                                             // 팔을 직접 움직이기 시작한다 (다른 관절 구동은 멈춰야 한다)
    void jointValuesChanged(const simul::urdf::JointValues& q);   // 시험이 관절 값을 바꿨다
    void finished(const QString& summary);

private:
    struct Run {
        QColor color;
        QString label;
        double speed, length, maxError, rmsError;
        simul::Array<dhVector> trace;
        simul::Array<QPointF> error, velocity;
    };
    void onRobotChanged();
    void resetPoints();
    bool readPoints(simul::Array<dhVector>* out, QString* error) const;
    void preview();
    void onTimer();
    void collect();                // 새로 나온 기록을 지금 시험의 자취와 그래프에 옮긴다
    void redraw();
    void complete();
    void stop();
    void say(const QString& text, bool bad);

    ModelViewer* viewer_;
    simul::tracking::CurveTracker tracker_;
    simul::dynamics::Gravity gravity_;
    simul::Array<Run> runs_;
    simul::Array<dhVector> path_;
    size_t used_;                  // 옮긴 기록 수
    int nextColor_;
    bool updating_, visible_;
    QTimer* timer_;
    QElapsedTimer clock_;
    QComboBox* tool_;
    QComboBox* mode_;
    QComboBox* rate_;
    QDoubleSpinBox* speed_;
    QDoubleSpinBox* payload_;
    QTableWidget* points_;
    QPushButton* run_;
    QLabel* status_;
    QLabel* results_;
    TrackPlot* errorPlot_;
    TrackPlot* speedPlot_;
};

#endif  // CORECQT_CURVETRACKPANEL_H
