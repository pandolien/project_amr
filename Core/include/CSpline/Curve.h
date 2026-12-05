#ifndef CORE_CSPLINE_CURVE_H
#define CORE_CSPLINE_CURVE_H

#include "3d/dhVector.h"
#include "CBase/Array.h"

// 3차원 곡선의 공통 인터페이스. 새 곡선 종류(B-spline 등)는 이 클래스를 상속해
// MaxParam / SegmentCount / Knot / Position / FirstDerivative / SecondDerivative 만 만들면
// 길이, 거리 기준 위치, 일정 간격 샘플을 그대로 쓸 수 있다.
// 변수: u = 곡선 매개변수 (0 .. MaxParam), s = 시작점에서 곡선을 따라 잰 거리 (m).
// 파생 클래스는 곡선을 만들거나 바꾼 뒤 UpdateLength() 를 불러야 한다.
namespace simul {
namespace spline {

class Curve {
public:
    virtual ~Curve() {}

    virtual double MaxParam() const = 0;
    virtual size_t SegmentCount() const = 0;
    virtual double Knot(size_t i) const = 0;               // 구간 경계의 u (i = 0 .. SegmentCount)
    virtual dhVector Position(double u) const = 0;         // 범위 밖의 u 는 끝으로 자른다
    virtual dhVector FirstDerivative(double u) const = 0;  // dP/du
    virtual dhVector SecondDerivative(double u) const = 0; // d2P/du2

    bool Valid() const { return SegmentCount() > 0; }
    double Length() const { return s_.empty() ? 0.0 : s_.back(); }
    double ParamAtDistance(double s) const;                // 거리 s 에 해당하는 u (범위 밖은 끝)
    dhVector PositionAtDistance(double s) const { return Position(ParamAtDistance(s)); }
    dhVector TangentAtDistance(double s) const { return FirstDerivative(ParamAtDistance(s)).Unit(); }
    // 시작점부터 끝점까지 곡선 거리가 같은 점들. 간격은 spacing(m) 이하. 곡선이 없거나, spacing 이 0 이하이거나,
    // 점이 100만 개를 넘으면 false.
    bool Sample(double spacing, Array<dhVector>* out) const;

protected:
    void UpdateLength();

private:
    double speed(double u) const { return FirstDerivative(u).Norm(); }
    double integrate(double a, double b) const;
    Array<double> u_, s_;  // 거리 표
};

}  // namespace spline
}  // namespace simul

#endif  // CORE_CSPLINE_CURVE_H
