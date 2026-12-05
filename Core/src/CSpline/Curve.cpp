#include "CSpline/Curve.h"

#include <math.h>

namespace simul {
namespace spline {

namespace {
const int kPieces = 64;               // 구간 하나를 나누는 조각 수 (거리 표)
const double kMaxSamples = 1000000.0;
}

// 5점 가우스 구적: u 가 a 에서 b 까지일 때의 곡선 길이
double Curve::integrate(double a, double b) const {
    static const double x[5] = {0.0, -0.5384693101056831, 0.5384693101056831, -0.9061798459386640, 0.9061798459386640};
    static const double w[5] = {0.5688888888888889, 0.4786286704993665, 0.4786286704993665, 0.2369268850561891, 0.2369268850561891};
    const double mid = 0.5 * (a + b), half = 0.5 * (b - a);
    double sum = 0.0;
    for (int i = 0; i < 5; i++) sum += w[i] * speed(mid + half * x[i]);
    return sum * half;
}

void Curve::UpdateLength() {
    u_.clear();
    s_.clear();
    if (!Valid()) return;
    u_.push_back(Knot(0));
    s_.push_back(0.0);
    for (size_t k = 0; k < SegmentCount(); k++) {
        const double a = Knot(k), h = (Knot(k + 1) - a) / kPieces;
        for (int i = 1; i <= kPieces; i++) {
            const double u = i == kPieces ? Knot(k + 1) : a + h * i;
            const double len = integrate(u_.back(), u);
            u_.push_back(u);
            s_.push_back(s_.back() + len);
        }
    }
}

double Curve::ParamAtDistance(double s) const {
    if (s_.empty() || !(s > 0.0)) return 0.0;
    if (s >= s_.back()) return u_.back();
    size_t lo = 0, hi = s_.size() - 1;
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
        if (s_[mid] <= s) lo = mid;
        else hi = mid;
    }
    // 표의 한 칸 안에서 뉴턴법으로 다듬는다
    const double span = s_[hi] - s_[lo];
    double u = u_[lo] + (span > 0.0 ? (s - s_[lo]) / span : 0.0) * (u_[hi] - u_[lo]);
    for (int i = 0; i < 4; i++) {
        const double v = speed(u);
        if (v < 1e-12) break;
        u -= (s_[lo] + integrate(u_[lo], u) - s) / v;
        if (u < u_[lo]) u = u_[lo];
        if (u > u_[hi]) u = u_[hi];
    }
    return u;
}

bool Curve::Sample(double spacing, Array<dhVector>* out) const {
    if (!out || !Valid() || !(spacing > 0.0)) return false;
    const double n = ceil(Length() / spacing - 1e-9);
    if (!(n < kMaxSamples)) return false;
    const size_t count = n < 1.0 ? 1 : static_cast<size_t>(n);
    out->clear();
    out->reserve(count + 1);
    for (size_t i = 0; i <= count; i++)
        out->push_back(PositionAtDistance(Length() * static_cast<double>(i) / static_cast<double>(count)));
    return true;
}

}  // namespace spline
}  // namespace simul
