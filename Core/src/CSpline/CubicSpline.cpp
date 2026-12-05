#include "CSpline/CubicSpline.h"

#include <math.h>

namespace simul {
namespace spline {

namespace {
bool fail(String* error, const char* what) {
    if (error) *error = what;
    return false;
}
bool finite(const dhVector& v) { return isfinite(v.x) && isfinite(v.y) && isfinite(v.z); }
}

bool CubicSpline::Build(const Array<dhVector>& points, String* error) {
    const size_t n = points.size();
    if (n < 2) return fail(error, "점이 2개 이상 필요합니다");
    Array<double> knot(n, 0.0);
    for (size_t i = 0; i < n; i++) {
        if (!finite(points[i])) return fail(error, "점에 유한하지 않은 값이 있습니다");
        if (i == 0) continue;
        const double h = points[i].Norm(points[i - 1]);
        if (!(h > 1e-6) || !isfinite(h)) return fail(error, "이웃한 점이 겹치거나 너무 멉니다");
        knot[i] = knot[i - 1] + h;
    }
    // 점에서의 2차 미분 m 을 삼중대각 방정식(Thomas 알고리즘)으로 푼다. 양 끝은 0.
    Array<dhVector> m(n, dhVector());
    Array<double> c(n, 0.0);
    Array<dhVector> d(n, dhVector());
    for (size_t i = 1; i + 1 < n; i++) {
        const double h0 = knot[i] - knot[i - 1], h1 = knot[i + 1] - knot[i];
        const dhVector rhs = ((points[i + 1] - points[i]) / static_cast<float>(h1) -
                              (points[i] - points[i - 1]) / static_cast<float>(h0)) * 6.0f;
        const double denom = 2.0 * (h0 + h1) - h0 * c[i - 1];
        c[i] = h1 / denom;
        d[i] = (rhs - d[i - 1] * static_cast<float>(h0)) / static_cast<float>(denom);
    }
    for (size_t i = n - 1; i-- > 1;) m[i] = d[i] - m[i + 1] * static_cast<float>(c[i]);

    knot_.swap(knot);
    m_.swap(m);
    p_ = points;
    UpdateLength();
    return true;
}

dhVector CubicSpline::evaluate(double u, int order) const {
    if (!Valid()) return dhVector();
    if (!(u > 0.0)) u = 0.0;
    if (u > MaxParam()) u = MaxParam();
    size_t lo = 0, hi = knot_.size() - 1;
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
        if (knot_[mid] <= u) lo = mid;
        else hi = mid;
    }
    const double h = knot_[hi] - knot_[lo];
    const double b = (u - knot_[lo]) / h, a = 1.0 - b;
    double wp0, wp1, wm0, wm1;  // 두 점과 두 2차 미분의 가중치
    if (order == 0) {
        wp0 = a;
        wp1 = b;
        wm0 = (a * a * a - a) * h * h / 6.0;
        wm1 = (b * b * b - b) * h * h / 6.0;
    } else if (order == 1) {
        wp0 = -1.0 / h;
        wp1 = 1.0 / h;
        wm0 = -(3.0 * a * a - 1.0) * h / 6.0;
        wm1 = (3.0 * b * b - 1.0) * h / 6.0;
    } else {
        wp0 = wp1 = 0.0;
        wm0 = a;
        wm1 = b;
    }
    return p_[lo] * static_cast<float>(wp0) + p_[hi] * static_cast<float>(wp1) + m_[lo] * static_cast<float>(wm0) +
           m_[hi] * static_cast<float>(wm1);
}

}  // namespace spline
}  // namespace simul
