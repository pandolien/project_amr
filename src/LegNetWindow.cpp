#ifdef SIMUL_HAS_QT

#include "LegNetWindow.h"

#include <QApplication>
#include <QDir>
#include <QKeyEvent>
#include <QPainter>
#include <QResizeEvent>
#include <QShortcut>
#include <QTimer>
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

}  // namespace

LegNetWindow::LegNetWindow(QWidget* parent)
    : QWidget(parent), view_(new SimulView(this, 0)), backend_(view_->viewer()), engine_(&backend_), runner_(new SimulRunner(&engine_, this)), net_(0), camX_(0), camY_(0), text_(new QLabel(this)) {
    setWindowTitle(QString::fromUtf8("다리 신경망 보기"));
    engine_.SetListener(&walk_);
    text_->setTextFormat(Qt::RichText);
    text_->setAttribute(Qt::WA_TransparentForMouseEvents);
    text_->setStyleSheet("QLabel { background: rgba(20,22,28,200); color: #f0f0f0; padding: 10px 14px; border-radius: 6px; font-size: 15px; }");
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
    simul::legnet::LegTable table;
    if (!readText(d.filePath("truth.csv"), &text, error)) return false;
    if (!table.Parse(text, &err)) { *error = "truth.csv: " + ToQ(err); return false; }
    walk_.SetTable(table);
    for (int i = 0; i < kNets; i++) {
        const QString name = QString("net%1.txt").arg(i + 1);
        if (!readText(d.filePath(name), &text, error)) return false;
        if (!nets_[i].Parse(text, &err)) { *error = name + ": " + ToQ(err); return false; }
    }
    walk_.SetNet(nets_[net_]);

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
    view_->viewer()->SetCamera(dhVector(0, 0, 0.5f), 3.2, -1.5707963, 0.12);   // 옆에서: 오른쪽이 앞
    runner_->Start();
}

void LegNetWindow::SetSpeed(double v) { walk_.SetSpeed(static_cast<double>(qRound(v * 10.0)) / 10.0); refreshText(); }
void LegNetWindow::SelectNet(int i) {
    if (i < 0 || i >= kNets) return;
    net_ = i;
    walk_.SetNet(nets_[i]);
    refreshText();
}
void LegNetWindow::toggleInPlace() { walk_.SetInPlace(!walk_.InPlace()); refreshText(); }
void LegNetWindow::HoldPhase(double p) { walk_.SetInPlace(true); walk_.SetPhase(p); walk_.SetPaused(true); }
void LegNetWindow::togglePause() { walk_.SetPaused(!walk_.Paused()); refreshText(); }
void LegNetWindow::toggleSlow() { walk_.SetTimeScale(walk_.TimeScale() < 1.0 ? 1.0 : 0.25); refreshText(); }

void LegNetWindow::refreshText() {
    using simul::legnet::kLeftKnee;
    using simul::legnet::kRightKnee;
    const double* t = walk_.TruthDeg();
    const double* n = walk_.NetDeg();
    const bool learned = walk_.SpeedLearned();
    const double cycle = simul::sim::LegWalk::CycleSeconds(walk_.NetSpeed());
    const bool standing = !walk_.InPlace() && walk_.Velocity() == 0;
    QString s = QString::fromUtf8("<b>%1 m/s</b> %2 &nbsp; 한 주기 %3초 &nbsp; 박자 %4%5")
                    .arg(walk_.InPlace() ? walk_.Speed() : walk_.Velocity(), 0, 'f', 1)
                    .arg(QString::fromUtf8(standing ? "(서 있음)" : walk_.InPlace() && learned ? "제자리 (배운 속도)" : walk_.InPlace() ? "제자리 <span style='color:#ffb35c'>(안 배운 속도)</span>" : learned ? "(배운 속도)" : "<span style='color:#ffb35c'>(안 배운 속도)</span>"))
                    .arg(cycle, 0, 'f', 2)
                    .arg(walk_.Phase(), 0, 'f', 2)
                    .arg(QString::fromUtf8(walk_.Paused() ? " &nbsp; [멈춤]" : (walk_.TimeScale() < 1.0 ? " &nbsp; [1/4 빠르기]" : "")));
    s += QString::fromUtf8("<br>왼쪽 회색 = 정답 %1 m/s%2 &nbsp; 오른쪽 색깔 = 신경망 %3번 (파랑 왼다리, 주황 오른다리)")
             .arg(walk_.TruthSpeed(), 0, 'f', 1)
             .arg(QString::fromUtf8(learned ? "" : " (가장 가까운 속도)"))
             .arg(net_ + 1);
    s += QString::fromUtf8("<br>왼무릎: 정답 %1°, 신경망 %2°").arg(t[kLeftKnee], 0, 'f', 0).arg(n[kLeftKnee], 0, 'f', 0);
    if (n[kLeftKnee] < -2.0 || n[kRightKnee] < -2.0) s += QString::fromUtf8(" &nbsp; <span style='color:#ff7b6b'>무릎이 거꾸로 꺾임</span>");
    if (!walk_.LastError().empty()) s += "<br><span style='color:#ff7b6b'>" + ToQ(walk_.LastError()).toHtmlEscaped() + "</span>";
    s += QString::fromUtf8("<br><span style='color:#b8bcc6'>W A S D 또는 화살표 이동 &nbsp; Shift 달리기 5.0 &nbsp; [ ] 걷는 속도 %1 m/s<br>1 2 3 신경망 바꾸기 &nbsp; T 제자리 걷기 &nbsp; F 느리게 &nbsp; Space 멈춤 &nbsp; 마우스로 돌려 보기</span>").arg(walk_.Speed(), 0, 'f', 1);
    text_->setText(s);
    text_->adjustSize();
    text_->move(12, 12);
    text_->raise();
}

void LegNetWindow::resizeEvent(QResizeEvent* e) { view_->setGeometry(QRect(QPoint(0, 0), e->size())); }

QImage LegNetWindow::Grab() {
    QImage img = view_->viewer()->grabFramebuffer();
    QPainter p(&img);
    p.drawPixmap(text_->pos(), text_->grab());
    return img;
}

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
