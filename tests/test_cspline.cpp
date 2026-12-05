// CSpline 테스트: 점 통과, 직선, 연속성, 끝 조건, 길이, 거리 기준 샘플, 잘못된 입력
#include <math.h>
#include <stdio.h>

#include "CSpline/CubicSpline.h"

using namespace simul;
using namespace simul::spline;

namespace {

int g_fail = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL: %s\n", what);
        ++g_fail;
    }
}
bool near(double a, double b, double tol) { return fabs(a - b) <= tol; }
bool nearV(const dhVector& a, const dhVector& b, double tol) { return a.Norm(b) <= tol; }

Array<dhVector> wavy() {
    Array<dhVector> p;
    p.push_back(dhVector(0.0f, 0.0f, 0.0f));
    p.push_back(dhVector(1.0f, 1.0f, 0.5f));
    p.push_back(dhVector(1.5f, 0.0f, 1.0f));
    p.push_back(dhVector(3.0f, -1.0f, 0.2f));
    return p;
}

void testThroughPoints() {
    CubicSpline s;
    Array<dhVector> p = wavy();
    check(s.Build(p), "build");
    check(s.PointCount() == 4, "point count");
    for (size_t i = 0; i < p.size(); i++) check(nearV(s.Position(s.Knot(i)), p[i], 1e-5), "passes through point");
    check(near(s.Knot(0), 0.0, 1e-12) && near(s.Knot(3), s.MaxParam(), 1e-12), "knot range");
    check(nearV(s.Position(-1.0), p[0], 1e-5) && nearV(s.Position(s.MaxParam() + 1.0), p[3], 1e-5), "clamped outside range");
}

void testSmooth() {
    CubicSpline s;
    s.Build(wavy());
    const double e = 1e-7;
    for (size_t i = 1; i + 1 < s.PointCount(); i++) {
        const double u = s.Knot(i);
        check(nearV(s.FirstDerivative(u - e), s.FirstDerivative(u + e), 1e-4), "C1 continuous");
        check(nearV(s.SecondDerivative(u - e), s.SecondDerivative(u + e), 1e-4), "C2 continuous");
    }
    check(s.SecondDerivative(0.0).Norm() < 1e-5f && s.SecondDerivative(s.MaxParam()).Norm() < 1e-5f, "natural ends");
    const double u = 0.7, h = 1e-3;
    check(nearV(s.FirstDerivative(u), (s.Position(u + h) - s.Position(u - h)) / static_cast<float>(2 * h), 1e-3), "derivative matches");
}

void testLineAndLength() {
    Array<dhVector> p;
    p.push_back(dhVector(0.0f, 0.0f, 0.0f));
    p.push_back(dhVector(1.0f, 2.0f, 2.0f));
    p.push_back(dhVector(3.0f, 6.0f, 6.0f));
    CubicSpline s;
    check(s.Build(p), "build line");
    check(near(s.Length(), 9.0, 1e-5), "line length");
    check(nearV(s.PositionAtDistance(4.5), dhVector(1.5f, 3.0f, 3.0f), 1e-4), "position at distance");
    check(nearV(s.TangentAtDistance(4.5), dhVector(1.0f / 3, 2.0f / 3, 2.0f / 3), 1e-4), "unit tangent");
    check(near(s.ParamAtDistance(-1.0), 0.0, 1e-12) && near(s.ParamAtDistance(100.0), s.MaxParam(), 1e-9), "distance clamped");
}

void testSample() {
    CubicSpline s;
    s.Build(wavy());
    Array<dhVector> out;
    check(s.Sample(0.05, &out), "sample");
    check(out.size() > 2 && nearV(out.front(), wavy()[0], 1e-5) && nearV(out.back(), wavy()[3], 1e-4), "sample ends");
    const double step = s.Length() / static_cast<double>(out.size() - 1);
    check(step <= 0.05 + 1e-9, "sample spacing bound");
    for (size_t i = 1; i < out.size(); i++) check(near(out[i].Norm(out[i - 1]), step, step * 0.01), "even spacing");
    check(!s.Sample(0.0, &out) && !s.Sample(-1.0, &out), "bad spacing");
    check(!s.Sample(1e-12, &out), "too many samples");
}

void testInvalid() {
    CubicSpline s;
    Array<dhVector> p;
    String err;
    check(!s.Valid() && near(s.Length(), 0.0, 0.0) && s.Position(0.0).Norm() == 0.0f, "empty");
    Array<dhVector> out;
    check(!s.Sample(0.1, &out), "sample empty");
    p.push_back(dhVector(1.0f, 0.0f, 0.0f));
    check(!s.Build(p, &err) && !err.empty(), "one point");
    p.push_back(dhVector(1.0f, 0.0f, 0.0f));
    check(!s.Build(p), "duplicate point");
    p[1] = dhVector(static_cast<float>(NAN), 0.0f, 0.0f);
    check(!s.Build(p), "nan point");
    check(s.Build(wavy()) && !s.Build(p) && s.PointCount() == 4, "failed build keeps old curve");
}

}  // namespace

int main() {
    testThroughPoints();
    testSmooth();
    testLineAndLength();
    testSample();
    testInvalid();
    if (g_fail == 0) printf("test_cspline OK\n");
    return g_fail ? 1 : 0;
}
