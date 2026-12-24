#ifdef SIMUL_HAS_QT

#include "LegNetWindow.h"

#include <QApplication>
#include <QDir>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLocale>
#include <QPainter>
#include <QPushButton>
#include <QResizeEvent>
#include <QShortcut>
#include <QTimer>
#include <QVBoxLayout>
#include <stdio.h>

#include "CBase/File.h"
#include "CoreQt/QtString.h"

using simulqt::ToQ;

namespace {

bool readText(const QString& path, simul::String* out, QString* error) {
    simul::Array<unsigned char> bytes;
    simul::String err;
    if (!simul::ReadAllBytes(simulqt::FromQLocal8Bit(path), &bytes, &err)) {
        *error = path + ": " + ToQ(err);
        return false;
    }
    *out = simul::String(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    return true;
}

const int kSteps[LegNetWindow::kStages] = {0, 10, 30, 100, 300, 1000, 5000, 20000};   // 배운 정도마다 가중치를 고친 횟수

}  // namespace

LegNetWindow::LegNetWindow(QWidget* parent)
    : QWidget(parent), view_(new SimulView(this, 0)), backend_(view_->viewer()), engine_(&backend_), runner_(new SimulRunner(&engine_, this)), net_(0), stage_(kStages - 1), error_(0), errorSpeed_(-1), camX_(0), camY_(0),
      side_(new QWidget(this)), panel_(new LegNetPanel(side_)), stageSlider_(new QSlider(Qt::Horizontal, side_)), stageText_(new QLabel(side_)), keys_(new QLabel(this)) {
    setWindowTitle(QString::fromUtf8("다리 신경망 보기"));
    engine_.SetListener(&walk_);
    keys_->setAttribute(Qt::WA_TransparentForMouseEvents);
    keys_->setStyleSheet("QLabel { background: rgba(20,22,28,190); color: #e6e8ec; padding: 7px 12px; font-size: 14px; }");

    side_->setAutoFillBackground(true);
    side_->setStyleSheet("QWidget { background: #1f222a; color: #eeeff2; font-size: 14px; }"
                         "QPushButton { background: #3a3f4c; border: none; border-radius: 5px; padding: 10px 4px; font-weight: bold; } QPushButton:hover { background: #4b5162; } QPushButton:pressed { background: #5d6478; }"
                         "QSlider::groove:horizontal { height: 8px; background: #4b5162; border-radius: 4px; } QSlider::sub-page:horizontal { background: #ffd640; border-radius: 4px; }"
                         "QSlider::handle:horizontal { width: 22px; height: 22px; margin: -7px 0; background: #ffffff; border-radius: 11px; }");
    QVBoxLayout* col = new QVBoxLayout(side_);
    col->setContentsMargins(0, 8, 0, 12);
    col->addWidget(panel_, 1);
    QVBoxLayout* low = new QVBoxLayout;
    low->setContentsMargins(14, 0, 14, 0);
    low->addWidget(stageText_);
    stageSlider_->setRange(0, kStages - 1);
    stageSlider_->setPageStep(1);
    stageSlider_->setValue(stage_);
    stageSlider_->setFocusPolicy(Qt::NoFocus);   // 키는 모두 다리를 움직이는 데 쓴다
    stageSlider_->setMinimumHeight(28);
    connect(stageSlider_, &QSlider::valueChanged, this, [this](int v) { SetStage(v); });
    low->addWidget(stageSlider_);
    QLabel* hint = new QLabel(QString::fromUtf8("← 배우기 전        끌어서 비교하기        다 배움 →"), side_);
    hint->setAlignment(Qt::AlignCenter);
    hint->setStyleSheet("color: #a8adb8; font-size: 13px;");
    low->addWidget(hint);
    QHBoxLayout* row = new QHBoxLayout;
    const struct { const char* name; double speed; } buttons[3] = {{"걷기", 1.4}, {"안 배운 3.0", 3.0}, {"뛰기", 5.0}};
    for (int i = 0; i < 3; i++) {
        QPushButton* b = new QPushButton(QString::fromUtf8(buttons[i].name), side_);
        b->setFocusPolicy(Qt::NoFocus);
        const double v = buttons[i].speed;
        connect(b, &QPushButton::clicked, this, [this, v]() { WalkInPlace(v); });
        row->addWidget(b, 1);
    }
    low->addLayout(row);
    col->addLayout(low);
    for (int i = 0; i < 5; i++) held_[i] = false;
    connect(runner_, &SimulRunner::ticked, this, [this](double) { onTick(); });
    addKey(Qt::Key_BracketRight, &LegNetWindow::faster);
    addKey(Qt::Key_BracketLeft, &LegNetWindow::slower);
    addKey(Qt::Key_1, &LegNetWindow::net1);
    addKey(Qt::Key_2, &LegNetWindow::net2);
    addKey(Qt::Key_3, &LegNetWindow::net3);
    addKey(Qt::Key_Space, &LegNetWindow::togglePause);
    addKey(Qt::Key_F, &LegNetWindow::toggleSlow);
    addKey(Qt::Key_T, &LegNetWindow::toggleInPlace);
    qApp->installEventFilter(this);
}

LegNetWindow::~LegNetWindow() { runner_->Stop(); }

void LegNetWindow::addKey(int key, void (LegNetWindow::*fn)()) {
    QShortcut* s = new QShortcut(QKeySequence(key), this);
    connect(s, &QShortcut::activated, this, fn);
}

bool LegNetWindow::eventFilter(QObject* obj, QEvent* e) {
    if (e->type() == QEvent::WindowDeactivate) {   // 창을 벗어나면 뗀 것으로 본다 (키가 눌린 채 남지 않게)
        for (int i = 0; i < 5; i++) held_[i] = false;
        drive();
    } else if (e->type() == QEvent::KeyPress || e->type() == QEvent::KeyRelease) {
        const QKeyEvent* k = static_cast<QKeyEvent*>(e);
        int slot = -1;
        switch (k->key()) {
            case Qt::Key_W: case Qt::Key_Up: slot = 0; break;
            case Qt::Key_S: case Qt::Key_Down: slot = 1; break;
            case Qt::Key_A: case Qt::Key_Left: slot = 2; break;
            case Qt::Key_D: case Qt::Key_Right: slot = 3; break;
            case Qt::Key_Shift: slot = 4; break;
            default: break;
        }
        if (slot >= 0) {
            if (!k->isAutoRepeat()) held_[slot] = e->type() == QEvent::KeyPress;
            if (slot < 4 && held_[slot]) walk_.SetInPlace(false);   // 움직이는 키를 누르면 제자리 걷기를 끝낸다
            drive();
            return true;
        }
    }
    return QWidget::eventFilter(obj, e);
}

void LegNetWindow::drive() { walk_.Drive((held_[0] ? 1 : 0) - (held_[1] ? 1 : 0), (held_[2] ? 1 : 0) - (held_[3] ? 1 : 0), held_[4]); }

void LegNetWindow::onTick() {
    // 카메라가 로봇을 따라간다 (마우스로 돌린 방향과 거리는 그대로)
    ModelViewer* v = view_->viewer();
    dhVector c = v->CameraTarget();
    c.x += static_cast<float>(walk_.X() - camX_);
    c.y += static_cast<float>(walk_.Y() - camY_);
    camX_ = walk_.X();
    camY_ = walk_.Y();
    v->SetCamera(c, v->CameraDistance(), v->CameraYaw(), v->CameraPitch());
    refreshText();
}

bool LegNetWindow::Load(const QString& dir, QString* error) {
    const QDir d(dir);
    simul::String text, err;
    if (!readText(d.filePath("truth.csv"), &text, error)) return false;
    if (!table_.Parse(text, &err)) { *error = "truth.csv: " + ToQ(err); return false; }
    walk_.SetTable(table_);
    for (int i = 0; i < kNets; i++) {
        for (int s = 0; s < kStages; s++) {
            const QString name = s == kStages - 1 ? QString("net%1.txt").arg(i + 1) : QString("learn/net%1_%2.txt").arg(i + 1).arg(kSteps[s]);
            if (!readText(d.filePath(name), &text, error)) return false;
            if (!nets_[i][s].Parse(text, &err)) { *error = name + ": " + ToQ(err); return false; }
        }
    }
    useNet();

    ModelViewer* v = view_->viewer();
    v->SetFallEnabled(false);
    v->SetMouseEditEnabled(false);
    v->SetShowGrid(false);          // 바닥 모델에 1 m 눈금이 있다
    v->SetScaleInfoVisible(false);
    if (!v->AddFile(d.filePath("legs_truth.urdf"), error) || !v->AddFile(d.filePath("legs_net.urdf"), error) || !v->AddFile(d.filePath("floor.urdf"), error)) return false;
    walk_.SetModels(simulqt::FromQ(v->ModelName(0)), simulqt::FromQ(v->ModelName(1)));
    walk_.SetStart(0, -0.75, 0);
    walk_.SetStart(1, 0.75, 0);
    ModelViewer::SunSettings sun;
    sun.enabled = true;
    v->SetSun(sun);
    return true;
}

void LegNetWindow::Start() {
    runner_->StepOnce();   // 첫 자세를 잡고
    runner_->StepOnce();   // (명령은 다음 틱에 적용된다)
    view_->viewer()->SetCamera(dhVector(0, 0, 0.5f), 3.6, -1.5707963, 0.12);   // 옆에서: 오른쪽이 앞
    runner_->Start();
}

void LegNetWindow::SetSpeed(double v) { walk_.SetSpeed(static_cast<double>(qRound(v * 10.0)) / 10.0); refreshText(); }
void LegNetWindow::SelectNet(int i) {
    if (i < 0 || i >= kNets) return;
    net_ = i;
    useNet();
}
void LegNetWindow::SetStage(int s) {
    if (s < 0 || s >= kStages) return;
    stage_ = s;
    if (stageSlider_->value() != s) stageSlider_->setValue(s);
    useNet();
}
void LegNetWindow::useNet() {
    walk_.SetNet(nets_[net_][stage_]);
    errorSpeed_ = -1;
    refreshText();
}
void LegNetWindow::WalkInPlace(double v) {
    walk_.SetInPlace(true);
    walk_.SetPaused(false);
    SetSpeed(v);
}
void LegNetWindow::toggleInPlace() { walk_.SetInPlace(!walk_.InPlace()); refreshText(); }
void LegNetWindow::HoldPhase(double p) { walk_.SetInPlace(true); walk_.SetPhase(p); walk_.SetPaused(true); }
void LegNetWindow::togglePause() { walk_.SetPaused(!walk_.Paused()); refreshText(); }
void LegNetWindow::toggleSlow() { walk_.SetTimeScale(walk_.TimeScale() < 1.0 ? 1.0 : 0.25); refreshText(); }

void LegNetWindow::refreshText() {
    LegNetPanel::View v;
    v.speed = walk_.NetSpeed();
    v.phase = walk_.Phase();
    v.learned = walk_.SpeedLearned();
    v.standing = !walk_.InPlace() && walk_.Velocity() == 0;
    if (v.learned && errorSpeed_ != v.speed) {
        error_ = simul::legnet::AverageError(nets_[net_][stage_], table_, v.speed);
        errorSpeed_ = v.speed;
    }
    v.error = error_;
    double deg[simul::legnet::kJoints];
    nets_[net_][stage_].Eval(v.speed, v.phase, deg, &v.hidden);
    if (v.standing) for (size_t j = 0; j < v.hidden.size(); j++) v.hidden[j] = 0;   // 서 있을 때는 신경망을 쓰지 않는다
    for (int k = 0; k < simul::legnet::kJoints; k++) {
        v.net[k] = walk_.NetDeg()[k];
        v.truth[k] = walk_.TruthDeg()[k];
    }
    panel_->Show(v);

    const QString step = QLocale(QLocale::English).toString(kSteps[stage_]);
    stageText_->setText(stage_ == 0 ? QString::fromUtf8("<b>배우기 전</b> (아무 숫자나 넣은 상태)")
                                    : QString::fromUtf8("<b>%1번 고침</b>%2").arg(step, QString::fromUtf8(stage_ == kStages - 1 ? " (다 배움)" : " (배우는 중)")));

    QString s = QString::fromUtf8("왼쪽 회색 = 정답,  오른쪽 색깔 = 신경망 %1번%2\nWASD 움직이기   Shift 달리기   Space 멈춤   F 느리게   1 2 3 신경망 바꾸기")
                    .arg(net_ + 1)
                    .arg(QString::fromUtf8(walk_.Paused() ? "   [멈춤]" : (walk_.TimeScale() < 1.0 ? "   [느리게]" : "")));
    if (!walk_.LastError().empty()) s += "\n" + ToQ(walk_.LastError());
    if (keys_->text() != s) {
        keys_->setText(s);
        layoutAll();
    }
}

void LegNetWindow::layoutAll() {
    const int sideW = 360;
    view_->setGeometry(0, 0, width() - sideW, height());
    side_->setGeometry(width() - sideW, 0, sideW, height());
    keys_->adjustSize();
    keys_->move(10, 10);
    keys_->raise();
}

void LegNetWindow::resizeEvent(QResizeEvent*) { layoutAll(); }

QImage LegNetWindow::Grab() { return grab().toImage(); }

int RunLegNetWindow(const QString& dir, double speed, int net, double phase, const QString& shot, const QSize& size) {
    LegNetWindow w;
    QString err;
    if (!w.Load(dir, &err)) {
        fprintf(stderr, "다리 신경망을 열 수 없습니다: %s\n", err.toUtf8().constData());
        return 1;
    }
    w.SetSpeed(speed);
    w.SelectNet(net);
    if (phase >= 0) w.HoldPhase(phase);
    else w.WalkInPlace(speed);   // 열자마자 걷는 모습이 보이게
    w.setMinimumSize(900, 660);
    w.resize(size);
    w.show();
    w.Start();
    if (!shot.isEmpty())
        QTimer::singleShot(1200, &w, [&w, shot]() {
            const bool ok = w.Grab().save(shot);
            if (!ok) fprintf(stderr, "화면 저장 실패: %s\n", shot.toUtf8().constData());
            qApp->exit(ok ? 0 : 1);
        });
    return qApp->exec();
}

#endif  // SIMUL_HAS_QT
