#ifndef CORE_CSPLINE_CUBICSPLINE_H
#define CORE_CSPLINE_CUBICSPLINE_H

#include "CBase/String.h"
#include "CSpline/Curve.h"

// 입력한 점을 모두 지나는 자연 3차 스플라인 (위치, 1차, 2차 미분이 연속, 양 끝의 2차 미분 = 0).
// 매개변수 u 는 이웃한 점 사이의 직선 거리를 누적한 값이다.
namespace simul {
namespace spline {

class CubicSpline : public Curve {
public:
    // 점은 2개 이상, 모두 유한한 값, 이웃한 점은 서로 달라야 한다. 실패하면 기존 곡선은 그대로다.
    bool Build(const Array<dhVector>& points, String* error = nullptr);
    size_t PointCount() const { return knot_.size(); }

    double MaxParam() const override { return knot_.empty() ? 0.0 : knot_.back(); }
    size_t SegmentCount() const override { return knot_.size() < 2 ? 0 : knot_.size() - 1; }
    double Knot(size_t i) const override { return knot_[i]; }
    dhVector Position(double u) const override { return evaluate(u, 0); }
    dhVector FirstDerivative(double u) const override { return evaluate(u, 1); }
    dhVector SecondDerivative(double u) const override { return evaluate(u, 2); }

private:
    dhVector evaluate(double u, int order) const;
    Array<double> knot_;
    Array<dhVector> p_, m_;  // 점, 점에서의 2차 미분
};

}  // namespace spline
}  // namespace simul

#endif  // CORE_CSPLINE_CUBICSPLINE_H
