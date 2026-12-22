#include "CoreQt/CurveTrackPanel.h"

#include <math.h>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include "CoreQt/ModelViewer.h"
#include "CoreQt/QtString.h"

using simul::tracking::CurveTracker;
using simul::tracking::TrackSample;

namespace {
const int kMaxRuns = 4;   // 겹쳐 비교하는 시험 수
const QColor kColors[kMaxRuns] = {QColor(0xe8, 0x71, 0x0a), QColor(0x1f, 0x9d, 0x78), QColor(0x7b, 0x5b, 0xd6), QColor(0x2a, 0x78, 0xd6)};
const QColor kSurface(0xfc, 0xfc, 0xfb), kInk(0x0b, 0x0b, 0x0b), kInk2(0x52, 0x51, 0x4e), kGrid(0xe6, 0xe5, 0xe1);

double NiceStep(double span, int maxTicks) {   // 1, 2, 5 x 10^n
    if (!(span > 0)) return 1;
    const double raw = span / maxTicks, p = pow(10.0, floor(log10(raw))), f = raw / p;
    return (f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10) * p;
}

QVector4D ToVec(const QColor& c) {
    return QVector4D(static_cast<float>(c.redF()), static_cast<float>(c.greenF()), static_cast<float>(c.blueF()), 1.0f);
}
}  // namespace

TrackPlot::TrackPlot(const QString& title, QWidget* parent) : QWidget(parent), title_(title), xMax_(1.0), reference_(0.0) { setMinimumSize(240, 120); }

void TrackPlot::SetSeries(const simul::Array<Series>& series, double xMax, double reference) {
    series_ = series;
    xMax_ = xMax > 0 ? xMax : 1.0;
    reference_ = reference;
    update();
}

void TrackPlot::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), kSurface);
    QFont f = font();
    f.setPointSize(9);
    p.setFont(f);
    p.setPen(kInk);
    p.drawText(QPointF(8, 15), title_);
    const QRectF box(40, 24, width() - 52, height() - 24 - 32);
    double yMax = reference_;
    for (size_t i = 0; i < series_.size(); i++)
        for (size_t k = 0; k < series_[i].points.size(); k++) yMax = qMax(yMax, series_[i].points[k].y());
    yMax = yMax > 0 ? yMax * 1.1 : 1.0;
    auto px = [&](double x, double y) { return QPointF(box.left() + x / xMax_ * box.width(), box.bottom() - y / yMax * box.height()); };
    const double ys = NiceStep(yMax, 4), xs = NiceStep(xMax_, 6);
    for (int i = 0; i * ys <= yMax; i++) {
        p.setPen(QPen(kGrid, 1));
        p.drawLine(px(0, i * ys), px(xMax_, i * ys));
        p.setPen(kInk2);
        p.drawText(QRectF(0, px(0, i * ys).y() - 8, box.left() - 5, 16), Qt::AlignRight | Qt::AlignVCenter, QString::number(i * ys));
    }
    p.setPen(kInk2);
    for (int i = 0; i * xs <= xMax_ + 1e-9; i++)
        p.drawText(QRectF(px(i * xs, 0).x() - 24, box.bottom() + 2, 48, 14), Qt::AlignCenter, QString::number(i * xs));
    p.drawText(QRectF(box.left(), box.bottom() + 15, box.width(), 14), Qt::AlignCenter, QString::fromUtf8("곡선 위 거리 (m)"));
    if (reference_ > 0) {
        p.setPen(QPen(kInk2, 1, Qt::DashLine));
        p.drawLine(px(0, reference_), px(xMax_, reference_));
    }
    p.setBrush(Qt::NoBrush);
    for (size_t i = 0; i < series_.size(); i++) {
        QPainterPath path;
        for (size_t k = 0; k < series_[i].points.size(); k++) {
            const QPointF q = px(series_[i].points[k].x(), series_[i].points[k].y());
            if (k == 0) path.moveTo(q);
            else path.lineTo(q);
        }
        p.setPen(QPen(series_[i].color, 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPath(path);
    }
}

CurveTrackPanel::CurveTrackPanel(ModelViewer* viewer, QWidget* parent)
    : QWidget(parent), viewer_(viewer), used_(0), nextColor_(0), updating_(false), visible_(false) {
    QVBoxLayout* top = new QVBoxLayout(this);
    QFormLayout* form = new QFormLayout;
    tool_ = new QComboBox;
    form->addRow(QString::fromUtf8("팔 끝 링크"), tool_);
    speed_ = new QDoubleSpinBox;
    speed_->setRange(0.01, 10.0);
    speed_->setSingleStep(0.1);
    speed_->setValue(0.6);
    speed_->setSuffix(" m/s");
    form->addRow(QString::fromUtf8("목표 속도 (등속)"), speed_);
    mode_ = new QComboBox;
    mode_->addItem(QString::fromUtf8("오차만 고치기"));
    mode_->addItem(QString::fromUtf8("필요한 힘 미리 계산"));
    mode_->setToolTip(QString::fromUtf8("오차만 고치기: 팔 무게를 받치고, 관절이 목표와 어긋나면 고친다 (중력 보상 + PD)\n"
                                        "필요한 힘 미리 계산: 목표 움직임에 필요한 토크를 역동역학으로 먼저 내고, 남은 오차만 고친다"));
    form->addRow(QString::fromUtf8("제어 방법"), mode_);
    payload_ = new QDoubleSpinBox;
    payload_->setRange(0.0, 100.0);
    payload_->setSingleStep(0.1);
    payload_->setSuffix(" kg");
    payload_->setToolTip(QString::fromUtf8("팔 끝에 든 물건의 무게. 제어기는 이 무게를 모른다"));
    form->addRow(QString::fromUtf8("로봇이 모르는 물건"), payload_);
    rate_ = new QComboBox;
    rate_->addItem(QString::fromUtf8("실제 속도"), 1.0);
    rate_->addItem(QString::fromUtf8("1/2 느리게"), 0.5);
    rate_->addItem(QString::fromUtf8("1/5 느리게"), 0.2);
    form->addRow(QString::fromUtf8("재생"), rate_);
    top->addLayout(form);

    top->addWidget(new QLabel(QString::fromUtf8("곡선이 지나는 점 (m, 로봇 기준). 숫자를 고치면 곡선이 바뀝니다")));
    points_ = new QTableWidget(0, 3);
    points_->setHorizontalHeaderLabels(QStringList() << "x" << "y" << "z");
    points_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    points_->verticalHeader()->setDefaultSectionSize(22);
    points_->setMinimumHeight(110);
    points_->setMaximumHeight(170);
    top->addWidget(points_);
    QHBoxLayout* edit = new QHBoxLayout;
    QPushButton* add = new QPushButton(QString::fromUtf8("점 추가"));
    QPushButton* del = new QPushButton(QString::fromUtf8("점 삭제"));
    QPushButton* def = new QPushButton(QString::fromUtf8("기본 곡선"));
    edit->addWidget(add);
    edit->addWidget(del);
    edit->addWidget(def);
    top->addLayout(edit);

    QHBoxLayout* go = new QHBoxLayout;
    run_ = new QPushButton(QString::fromUtf8("시험 시작"));
    QPushButton* clear = new QPushButton(QString::fromUtf8("결과 지우기"));
    go->addWidget(run_, 2);
    go->addWidget(clear, 1);
    top->addLayout(go);
    status_ = new QLabel;
    status_->setWordWrap(true);
    top->addWidget(status_);
    errorPlot_ = new TrackPlot(QString::fromUtf8("곡선에서 벗어난 거리 (mm)"));
    speedPlot_ = new TrackPlot(QString::fromUtf8("팔 끝 속도 (m/s), 점선 = 목표"));
    top->addWidget(errorPlot_, 1);
    top->addWidget(speedPlot_, 1);
    results_ = new QLabel;
    results_->setWordWrap(true);
    results_->setTextFormat(Qt::RichText);
    results_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    top->addWidget(results_);

    timer_ = new QTimer(this);
    timer_->setInterval(16);
    connect(timer_, &QTimer::timeout, this, &CurveTrackPanel::onTimer);
    connect(points_, &QTableWidget::cellChanged, this, [this](int, int) { if (!updating_) preview(); });
    connect(add, &QPushButton::clicked, this, [this]() {
        const int n = points_->rowCount();
        updating_ = true;
        points_->insertRow(n);
        for (int c = 0; c < 3; c++)   // 마지막 점에서 조금 옆에 놓는다 (같은 점이 이어지면 곡선을 만들 수 없다)
            points_->setItem(n, c, new QTableWidgetItem(QString::number((n > 0 && points_->item(n - 1, c) ? points_->item(n - 1, c)->text().toDouble() : 0.5) + (c == 2 ? 0.05 : 0.0), 'f', 3)));
        updating_ = false;
        preview();
    });
    connect(del, &QPushButton::clicked, this, [this]() {
        const int row = points_->currentRow() >= 0 ? points_->currentRow() : points_->rowCount() - 1;
        if (points_->rowCount() > 2) points_->removeRow(row);
        preview();
    });
    connect(def, &QPushButton::clicked, this, &CurveTrackPanel::resetPoints);
    connect(tool_, static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged), this, [this](int) { if (!updating_) resetPoints(); });
    connect(run_, &QPushButton::clicked, this, [this]() {
        if (Running()) {
            stop();
            say(QString::fromUtf8("시험을 멈췄습니다"), false);
            return;
        }
        QString err;
        if (!Start(&err)) say(err, true);
    });
    connect(clear, &QPushButton::clicked, this, [this]() {
        stop();
        runs_.clear();
        nextColor_ = 0;
        redraw();
    });
    connect(viewer_, &ModelViewer::robotChanged, this, &CurveTrackPanel::onRobotChanged);
    onRobotChanged();
}

void CurveTrackPanel::say(const QString& text, bool bad) {
    status_->setStyleSheet(bad ? "color: #c0392b;" : "");
    status_->setText(text);
}

bool CurveTrackPanel::Running() const { return timer_->isActive(); }

void CurveTrackPanel::stop() {
    timer_->stop();
    run_->setText(QString::fromUtf8("시험 시작"));
}

void CurveTrackPanel::onRobotChanged() {
    stop();
    runs_.clear();
    nextColor_ = 0;
    updating_ = true;
    tool_->clear();
    const simul::urdf::Robot& robot = viewer_->Robot();
    const int best = viewer_->HasRobot() ? simul::tracking::DefaultToolLink(robot) : -1;
    if (best >= 0) {
        for (size_t i = 0; i < robot.links.size(); i++) tool_->addItem(simulqt::ToQ(robot.links[i].name));
        tool_->setCurrentIndex(best);
    }
    updating_ = false;
    run_->setEnabled(best >= 0);
    resetPoints();
    if (best < 0) say(QString::fromUtf8("로봇팔(URDF)을 열면 시험할 수 있습니다"), false);
}

void CurveTrackPanel::resetPoints() {
    const simul::Array<dhVector> p = simul::tracking::DefaultCurvePoints(viewer_->Robot(), viewer_->CurrentJointValues(), tool_->currentIndex());
    updating_ = true;
    points_->setRowCount(static_cast<int>(p.size()));
    for (size_t i = 0; i < p.size(); i++) {
        const float v[3] = {p[i].x, p[i].y, p[i].z};
        for (int c = 0; c < 3; c++) points_->setItem(static_cast<int>(i), c, new QTableWidgetItem(QString::number(static_cast<double>(v[c]), 'f', 3)));
    }
    updating_ = false;
    preview();
}

bool CurveTrackPanel::readPoints(simul::Array<dhVector>* out, QString* error) const {
    out->clear();
    for (int r = 0; r < points_->rowCount(); r++) {
        float v[3] = {0, 0, 0};
        for (int c = 0; c < 3; c++) {
            bool ok = false;
            if (points_->item(r, c)) v[c] = points_->item(r, c)->text().toFloat(&ok);
            if (!ok) {
                *error = QString::fromUtf8("%1번째 점에 숫자가 아닌 값이 있습니다").arg(r + 1);
                return false;
            }
        }
        out->push_back(dhVector(v[0], v[1], v[2]));
    }
    return true;
}

// 점이 바뀌면 곡선만 다시 만들어 보여 준다. 다른 곡선의 결과와는 비교할 수 없으므로 지난 결과는 지운다.
void CurveTrackPanel::preview() {
    stop();
    runs_.clear();
    nextColor_ = 0;
    path_.clear();
    simul::Array<dhVector> pts;
    QString err;
    simul::spline::CubicSpline s;
    simul::String e;
    if (points_->rowCount() == 0) {
        redraw();
        return;
    }
    if (!readPoints(&pts, &err)) say(err, true);
    else if (!s.Build(pts, &e)) say(simulqt::ToQ(e), true);
    else {
        s.Sample(s.Length() / 200.0, &path_);
        say(QString::fromUtf8("곡선 길이 %1 m").arg(s.Length(), 0, 'f', 2), false);
    }
    redraw();
}

void CurveTrackPanel::SetInputs(double speed, simul::tracking::ControlMode mode, double payload) {
    speed_->setValue(speed);
    mode_->setCurrentIndex(static_cast<int>(mode));
    payload_->setValue(payload);
}

void CurveTrackPanel::SetPreviewVisible(bool on) {
    visible_ = on;
    if (!on) stop();
    redraw();
}

bool CurveTrackPanel::Start(QString* error) {
    stop();
    QString err;
    simul::Array<dhVector> pts;
    simul::String e;
    simul::tracking::TrackSettings s;
    s.speed = speed_->value();
    s.mode = static_cast<simul::tracking::ControlMode>(mode_->currentIndex());
    s.payload = payload_->value();
    s.gravity = gravity_;
    bool ok = readPoints(&pts, &err);
    if (ok && !tracker_.Setup(viewer_->Robot(), viewer_->CurrentJointValues(), tool_->currentIndex(), pts, s, &e)) {
        ok = false;
        err = simulqt::ToQ(e);
    }
    if (!ok) {
        if (error) *error = err;
        return false;
    }
    emit started();
    if (runs_.size() >= static_cast<size_t>(kMaxRuns)) runs_.erase(runs_.begin());
    Run r;
    r.color = kColors[nextColor_];
    nextColor_ = (nextColor_ + 1) % kMaxRuns;
    r.speed = s.speed;
    r.length = tracker_.Path().Length();
    r.maxError = r.rmsError = 0;
    r.label = QString::fromUtf8("%1 m/s, %2").arg(s.speed).arg(mode_->currentText());
    if (s.payload > 0) r.label += QString::fromUtf8(", 물건 %1 kg").arg(s.payload);
    runs_.push_back(r);
    used_ = 0;
    run_->setText(QString::fromUtf8("멈추기"));
    say(QString::fromUtf8("곡선을 따라가는 중"), false);
    clock_.start();
    timer_->start();
    return true;
}

void CurveTrackPanel::onTimer() {
    double dt = static_cast<double>(clock_.restart()) / 1000.0;
    if (dt > 0.05) dt = 0.05;   // 화면이 잠깐 멈췄다고 한꺼번에 건너뛰지 않는다
    tracker_.Step(dt * rate_->currentData().toDouble());
    const simul::urdf::JointValues q = tracker_.Values();
    viewer_->SetJointValues(q);
    emit jointValuesChanged(q);
    collect();
    redraw();
    if (tracker_.Done()) complete();
}

void CurveTrackPanel::Finish() {
    if (!Running()) return;
    tracker_.Run();
    const simul::urdf::JointValues q = tracker_.Values();
    viewer_->SetJointValues(q);
    emit jointValuesChanged(q);
    collect();
    complete();
}

void CurveTrackPanel::collect() {
    const simul::Array<TrackSample>& s = tracker_.Samples();
    Run& r = runs_.back();
    for (; used_ < s.size(); used_++) {
        if (used_ % 5 != 0 && used_ + 1 != s.size()) continue;   // 화면에는 1/100 초 간격이면 충분하다
        r.trace.push_back(s[used_].tip);
        r.error.push_back(QPointF(s[used_].distance, s[used_].error * 1000.0));
        r.velocity.push_back(QPointF(s[used_].distance, s[used_].speed));
    }
    r.maxError = tracker_.Stats().maxError;
    r.rmsError = tracker_.Stats().rmsError;
}

void CurveTrackPanel::complete() {
    stop();
    const simul::tracking::TrackStats& st = tracker_.Stats();
    QString text = QString::fromUtf8("끝: 최대 %1 mm, 평균(RMS) %2 mm 벗어남").arg(st.maxError * 1000.0, 0, 'f', 1).arg(st.rmsError * 1000.0, 0, 'f', 1);
    if (st.peakTorqueRatio >= 1.0) text += QString::fromUtf8("\n모터 토크가 한계에 닿았습니다");
    if (st.peakVelocityRatio > 1.0) text += QString::fromUtf8("\n관절 속도가 한계의 %1배입니다. 실제 로봇은 이 속도로 가지 못합니다").arg(st.peakVelocityRatio, 0, 'f', 2);
    say(text, st.peakTorqueRatio >= 1.0 || st.peakVelocityRatio > 1.0);
    redraw();
    emit finished(runs_.back().label + QString::fromUtf8(". ") + QString(text).replace('\n', ' '));
}

void CurveTrackPanel::redraw() {
    simul::Array<ModelViewer::OverlayLine> lines;
    simul::Array<TrackPlot::Series> err, vel;
    double xMax = 0, ref = 0;
    QString html;
    if (visible_ && !path_.empty()) {
        ModelViewer::OverlayLine c;
        c.points = path_;
        c.color = QVector4D(0.95f, 0.95f, 0.98f, 1.0f);
        c.width = 5.0f;
        lines.push_back(c);
    }
    for (size_t i = 0; i < runs_.size(); i++) {
        const Run& r = runs_[i];
        if (visible_) {
            ModelViewer::OverlayLine t;
            t.points = r.trace;
            t.color = ToVec(r.color);
            t.width = 3.0f;
            t.onTop = true;
            lines.push_back(t);
        }
        TrackPlot::Series e, v;
        e.color = v.color = r.color;
        e.points = r.error;
        v.points = r.velocity;
        err.push_back(e);
        vel.push_back(v);
        xMax = r.length;
        ref = r.speed;
        html += QString::fromUtf8("<div><span style='color:%1'>&#9632;</span> %2: 최대 <b>%3 mm</b></div>").arg(r.color.name()).arg(r.label).arg(r.maxError * 1000.0, 0, 'f', 1);
    }
    viewer_->SetOverlayLines(lines);
    errorPlot_->SetSeries(err, xMax, 0.0);
    speedPlot_->SetSeries(vel, xMax, ref);
    results_->setText(html);
}
