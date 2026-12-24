#ifdef SIMUL_HAS_QT

#include "LegNetPanel.h"

#include <QPainter>
#include <QPainterPath>
#include <math.h>

namespace {

const QColor kInk(238, 239, 242), kSub(168, 173, 184), kBox(46, 50, 60), kLeft(79, 155, 240), kRight(245, 130, 66), kGood(110, 205, 130), kWarn(255, 179, 92), kLit(255, 214, 64);

QString u8(const char* s) { return QString::fromUtf8(s); }

void text(QPainter& p, const QRectF& r, int flags, const QString& s, const QColor& c, int px, bool bold = false) {
    QFont f = p.font();
    f.setPixelSize(px);
    f.setBold(bold);
    p.setFont(f);
    p.setPen(c);
    p.drawText(r, flags | Qt::AlignVCenter, s);
}

}  // namespace

void LegNetPanel::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const double w = width(), m = 14;

    // 1. 넣는 것
    text(p, QRectF(m, 4, w - 2 * m, 26), Qt::AlignLeft, u8("1. 넣는 것"), kInk, 16, true);
    const QRectF in1(m, 34, (w - 2 * m - 10) / 2, 74), in2(in1.right() + 10, 34, in1.width(), 74);
    p.setPen(Qt::NoPen);
    p.setBrush(kBox);
    p.drawRoundedRect(in1, 6, 6);
    p.drawRoundedRect(in2, 6, 6);
    text(p, QRectF(in1.x() + 12, in1.y() + 8, in1.width(), 20), Qt::AlignLeft, u8("속도"), kSub, 14);
    text(p, QRectF(in1.x() + 12, in1.y() + 32, in1.width() - 16, 30), Qt::AlignLeft, v_.standing ? u8("멈춤") : QString::number(v_.speed, 'f', 1) + " m/s", v_.learned ? kInk : kWarn, 22, true);
    text(p, QRectF(in2.x() + 12, in2.y() + 8, in2.width(), 20), Qt::AlignLeft, u8("걸음 박자"), kSub, 14);
    text(p, QRectF(in2.x() + 12, in2.y() + 32, 60, 30), Qt::AlignLeft, QString::number(v_.phase, 'f', 2), kInk, 22, true);
    // 시계처럼 한 바퀴 = 두 걸음
    const QPointF c(in2.right() - 38, in2.center().y());
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(kSub, 2));
    p.drawEllipse(c, 24, 24);
    const double a = v_.phase * 6.283185307179586;
    const QPointF hand(c.x() + 24 * sin(a), c.y() - 24 * cos(a));
    p.setPen(QPen(kLit, 3));
    p.drawLine(c, hand);
    p.setPen(Qt::NoPen);
    p.setBrush(kLit);
    p.drawEllipse(hand, 5, 5);

    // 2. 신경망
    const double boxTop = 156, boxH = 92;
    p.setPen(QPen(kSub, 1.5));
    for (int i = 0; i < 2; i++) {   // 아래로 들어가는 선
        const double x = i == 0 ? in1.center().x() : in2.center().x();
        p.drawLine(QPointF(x, 110), QPointF(x, 120));
        p.drawLine(QPointF(x, 146), QPointF(x, boxTop - 2));
    }
    text(p, QRectF(m, 120, w - 2 * m, 26), Qt::AlignHCenter, u8("2. 신경망이 곱하고 더한다"), kInk, 16, true);
    p.setPen(Qt::NoPen);
    p.setBrush(kBox);
    p.drawRoundedRect(QRectF(m, boxTop, w - 2 * m, boxH), 6, 6);
    const int n = static_cast<int>(v_.hidden.size()), cols = 8;
    for (int j = 0; j < n && j < 2 * cols; j++) {
        const double h = fabs(v_.hidden[static_cast<size_t>(j)]);
        QColor fill = kLit;
        fill.setAlphaF(0.08 + 0.92 * (h > 1 ? 1 : h));
        p.setBrush(fill);
        p.setPen(QPen(QColor(120, 125, 138), 1));
        p.drawEllipse(QPointF(m + (w - 2 * m) * (j % cols + 0.5) / cols, boxTop + 22 + 28 * (j / cols)), 10, 10);
    }
    text(p, QRectF(m, boxTop + 66, w - 2 * m, 22), Qt::AlignHCenter, u8("칸이 밝을수록 지금 세게 일하는 중"), kSub, 13);

    // 3. 나오는 것
    p.setPen(QPen(kSub, 1.5));
    p.drawLine(QPointF(w / 2, boxTop + boxH + 2), QPointF(w / 2, boxTop + boxH + 14));
    const double top = 264;
    text(p, QRectF(m, top, w - 2 * m, 26), Qt::AlignLeft, u8("3. 나오는 것: 관절 각도"), kInk, 16, true);
    text(p, QRectF(m, top, w - 2 * m, 26), Qt::AlignRight, u8("파랑 왼다리, 주황 오른다리"), kSub, 12);
    static const char* const kNames[3] = {"엉덩이", "무릎", "발목"};
    const double lo = -40, hi = 100, x0 = m + 62, x1 = w - m - 50;
    const double zero = x0 + (0 - lo) / (hi - lo) * (x1 - x0);
    for (int leg = 0; leg < 2; leg++)
        for (int k = 0; k < 3; k++) {
            const int id = leg * 6 + 2 + k;
            const double y = top + 34 + leg * 76 + k * 23;
            const double v = v_.net[id], cl = v < lo ? lo : (v > hi ? hi : v);
            const double x = x0 + (cl - lo) / (hi - lo) * (x1 - x0);
            const QColor col = leg == 0 ? kLeft : kRight;
            text(p, QRectF(m, y, 60, 18), Qt::AlignLeft, u8(kNames[k]), col, 14);
            p.setPen(Qt::NoPen);
            p.setBrush(kBox);
            p.drawRect(QRectF(x0, y + 3, x1 - x0, 12));
            p.setBrush(col);
            p.drawRect(QRectF(x < zero ? x : zero, y + 3, fabs(x - zero), 12));
            if (v_.learned && !v_.standing) {   // 정답 자리
                const double t = v_.truth[id], tx = x0 + ((t < lo ? lo : (t > hi ? hi : t)) - lo) / (hi - lo) * (x1 - x0);
                p.setBrush(Qt::white);
                p.drawRect(QRectF(tx - 1.5, y, 3, 18));
            }
            text(p, QRectF(x1 + 4, y, 46, 18), Qt::AlignRight, QString::number(qRound(v)) + u8("°"), kInk, 14, true);
        }

    // 결과 한 줄
    QString big, small;
    QColor col = kGood;
    if (v_.standing) {
        big = u8("서 있음");
        small = u8("W 를 누르거나 아래 단추를 눌러 보세요");
        col = kSub;
    } else if (!v_.learned) {
        big = u8("배운 적 없는 속도");
        small = u8("정답이 없어서 신경망이 짐작한 자세입니다");
        col = kWarn;
    } else {
        big = u8("정답과 평균 %1° 차이").arg(v_.error, 0, 'f', 1);
        small = u8(v_.error < 1.5 ? "흰 줄(정답)을 거의 똑같이 따라갑니다" : "흰 줄(정답)에서 아직 벗어나 있습니다");
        if (v_.error >= 1.5) col = kWarn;
    }
    text(p, QRectF(m, top + 186, w - 2 * m, 28), Qt::AlignLeft, big, col, 19, true);
    text(p, QRectF(m, top + 212, w - 2 * m, 20), Qt::AlignLeft, small, kSub, 13);
}

#endif  // SIMUL_HAS_QT
