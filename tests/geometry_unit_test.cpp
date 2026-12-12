// Unit tests for the low-level geometry layer: vector math helpers, planView
// geometries (Line/Arc/Spiral/ParamPoly3), Poly3/CubicSpline, CubicBezier and
// RefLine.  The tests are self-contained (no .xodr files) and use a small CHECK
// macro that reports every failing expression instead of aborting on the first.

#include "CubicBezier.hpp"
#include "Geometries/Arc.h"
#include "Geometries/CubicSpline.h"
#include "Geometries/Line.h"
#include "Geometries/ParamPoly3.h"
#include "Geometries/Spiral.h"
#include "Math.hpp"
#include "RefLine.h"
#include "TestSupport.h"
#include "Utils.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{
constexpr double kPi = 3.14159265358979323846;
const double     kNaN = std::numeric_limits<double>::quiet_NaN();
const double     kInf = std::numeric_limits<double>::infinity();

// --------------------------------------------------------------------------
void test_vector_math()
{
    using namespace odr;
    const Vec2D a{{3.0, 4.0}};
    const Vec2D b{{1.0, 2.0}};

    const Vec2D sum = add(a, b);
    CHECK_NEAR(sum[0], 4.0, 1e-12);
    CHECK_NEAR(sum[1], 6.0, 1e-12);
    const Vec2D diff = sub(a, b);
    CHECK_NEAR(diff[0], 2.0, 1e-12);
    CHECK_NEAR(diff[1], 2.0, 1e-12);
    const Vec2D scaled = mut(2.0, a);
    CHECK_NEAR(scaled[0], 6.0, 1e-12);
    CHECK_NEAR(scaled[1], 8.0, 1e-12);

    CHECK_NEAR(norm(a), 5.0, 1e-12);
    CHECK_NEAR(squaredNorm(a), 25.0, 1e-12);
    CHECK_NEAR(euclDistance(a, Vec2D{{0.0, 0.0}}), 5.0, 1e-12);
    CHECK_NEAR(euclDistance(a, a), 0.0, 1e-12);

    const Vec2D unit = normalize(a);
    CHECK_NEAR(norm(unit), 1.0, 1e-12);
    CHECK_NEAR(unit[0], 0.6, 1e-12);
    CHECK_NEAR(unit[1], 0.8, 1e-12);

    const Vec3D x{{1.0, 0.0, 0.0}};
    const Vec3D y{{0.0, 1.0, 0.0}};
    const Vec3D z = crossProduct(x, y);
    CHECK_NEAR(z[0], 0.0, 1e-12);
    CHECK_NEAR(z[1], 0.0, 1e-12);
    CHECK_NEAR(z[2], 1.0, 1e-12);

    CHECK(sign(5.0) == 1);
    CHECK(sign(-2) == -1);
    CHECK(sign(0.0) == 0);

    CHECK(next_towards_zero(5) == 4);
    CHECK(next_towards_zero(-5) == -4);
    CHECK(next_towards_zero(0) == 0);
    CHECK(next_towards_zero(1) == 0);
    CHECK(next_towards_zero(-1) == 0);

    CHECK(string_format("%d-%s", 7, "ab") == "7-ab");
}

void test_golden_section_search()
{
    using namespace odr;
    const std::function<double(double)> parabola = [](double s) { return (s - 3.0) * (s - 3.0); };
    CHECK_NEAR(golden_section_search<double>(parabola, 0.0, 10.0, 1e-6), 3.0, 1e-4);
    const std::function<double(double)> linear = [](double s) { return s; };
    CHECK_NEAR(golden_section_search<double>(linear, 0.0, 10.0, 1e-6), 0.0, 1e-4);
}

// --------------------------------------------------------------------------
void test_line()
{
    using namespace odr;
    const Line line(10.0, 1.0, 2.0, kPi / 2, 5.0);
    CHECK(line.type == GeometryType_Line);
    CHECK_NEAR(line.length, 5.0, 0);

    Vec2D p = line.get_xy(10.0);
    CHECK_NEAR(p[0], 1.0, 1e-12);
    CHECK_NEAR(p[1], 2.0, 1e-12);
    p = line.get_xy(13.0);
    CHECK_NEAR(p[0], 1.0, 1e-12);
    CHECK_NEAR(p[1], 5.0, 1e-12);

    const Vec2D g = line.get_grad(12.0);
    CHECK_NEAR(g[0], 0.0, 1e-12);
    CHECK_NEAR(g[1], 1.0, 1e-12);

    const auto samples = line.approximate_linear(0.1);
    CHECK(samples.size() == 2);
    CHECK_NEAR(*samples.begin(), 10.0, 0);
    CHECK_NEAR(*samples.rbegin(), 15.0, 0);

    CHECK_THROWS(std::invalid_argument, line.approximate_linear(0.0));
    CHECK_THROWS(std::invalid_argument, line.approximate_linear(-1.0));
    CHECK_THROWS(std::invalid_argument, line.approximate_linear(kNaN));
    CHECK_THROWS(std::invalid_argument, Line(0, 0, 0, 0, 0).approximate_linear(0.1));
    CHECK_THROWS(std::invalid_argument, Line(0, 0, 0, 0, kInf).approximate_linear(0.1));

    const auto cloned = line.clone();
    CHECK(cloned != nullptr);
    CHECK(cloned->type == GeometryType_Line);
    CHECK_NEAR(cloned->get_xy(13.0)[1], 5.0, 1e-12);
}

void test_arc()
{
    using namespace odr;
    const double radius = 10.0;
    const Arc    arc(0.0, 0.0, 0.0, 0.0, kPi * radius / 2, 1.0 / radius);
    CHECK(arc.type == GeometryType_Arc);

    Vec2D p = arc.get_xy(0.0);
    CHECK_NEAR(p[0], 0.0, 1e-9);
    CHECK_NEAR(p[1], 0.0, 1e-9);
    p = arc.get_xy(arc.length);
    CHECK_NEAR(p[0], radius, 1e-9);
    CHECK_NEAR(p[1], radius, 1e-9);

    for (int i = 0; i <= 20; ++i)
    {
        const double s = arc.length * i / 20.0;
        CHECK_NEAR(euclDistance(arc.get_xy(s), Vec2D{{0.0, radius}}), radius, 1e-9);
    }

    Vec2D g = arc.get_grad(0.0);
    CHECK_NEAR(g[0], 1.0, 1e-9);
    CHECK_NEAR(g[1], 0.0, 1e-9);
    g = arc.get_grad(arc.length);
    CHECK_NEAR(g[0], 0.0, 1e-9);
    CHECK_NEAR(g[1], 1.0, 1e-9);
    CHECK_NEAR(norm(arc.get_grad(arc.length / 3)), 1.0, 1e-9);

    const Arc right(0.0, 0.0, 0.0, 0.0, kPi * radius / 2, -1.0 / radius);
    p = right.get_xy(right.length);
    CHECK_NEAR(p[0], radius, 1e-9);
    CHECK_NEAR(p[1], -radius, 1e-9);

    const Arc rotated(0.0, 5.0, 5.0, kPi / 2, kPi * radius / 2, 1.0 / radius);
    p = rotated.get_xy(rotated.length);
    CHECK_NEAR(p[0], 5.0 - radius, 1e-9);
    CHECK_NEAR(p[1], 5.0 + radius, 1e-9);

    const Arc flat(2.0, 1.0, 1.0, 0.0, 10.0, 0.0);
    p = flat.get_xy(7.0);
    CHECK_NEAR(p[0], 6.0, 1e-12);
    CHECK_NEAR(p[1], 1.0, 1e-12);
    CHECK(flat.approximate_linear(0.01).size() == 2);

    // Sampling: endpoints present, sagitta of every segment below eps.
    const double eps = 0.01;
    const auto   samples = arc.approximate_linear(eps);
    CHECK(samples.size() > 2);
    CHECK_NEAR(*samples.begin(), 0.0, 1e-12);
    CHECK_NEAR(*samples.rbegin(), arc.length, 1e-9);
    double prev_s = 0;
    bool   first = true;
    for (const double s : samples)
    {
        if (!first)
        {
            const Vec2D a = arc.get_xy(prev_s), b = arc.get_xy(s), m = arc.get_xy(0.5 * (prev_s + s));
            const Vec2D chord_mid{{0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])}};
            CHECK(euclDistance(m, chord_mid) <= eps * 1.001);
        }
        prev_s = s;
        first = false;
    }
    CHECK(arc.approximate_linear(0.0001).size() > samples.size());

    CHECK_THROWS(std::invalid_argument, arc.approximate_linear(0.0));
    CHECK_THROWS(std::invalid_argument, arc.approximate_linear(kNaN));
    CHECK_THROWS(std::invalid_argument, Arc(0, 0, 0, 0, 0, 0.1).approximate_linear(0.1));
    CHECK_THROWS(std::invalid_argument, Arc(0, 0, 0, 0, 10, kNaN).approximate_linear(0.1));
    CHECK_THROWS(std::length_error, Arc(0, 0, 0, 0, 1e6, 1.0).approximate_linear(1e-12));

    const auto cloned = arc.clone();
    CHECK_NEAR(cloned->get_xy(arc.length)[0], radius, 1e-9);
}

void test_spiral()
{
    using namespace odr;
    const Spiral straight(0.0, 1.0, 1.0, 0.0, 10.0, 0.0, 0.0);
    CHECK(straight.type == GeometryType_Spiral);
    Vec2D p = straight.get_xy(10.0);
    CHECK_NEAR(p[0], 11.0, 1e-9);
    CHECK_NEAR(p[1], 1.0, 1e-9);
    Vec2D g = straight.get_grad(5.0);
    CHECK_NEAR(g[0], 1.0, 1e-9);
    CHECK_NEAR(g[1], 0.0, 1e-9);

    // Constant non-zero curvature degenerates to an arc.
    const double radius = 20.0;
    const Spiral circle(0.0, 0.0, 0.0, 0.0, kPi * radius / 2, 1.0 / radius, 1.0 / radius);
    const Arc    arc(0.0, 0.0, 0.0, 0.0, kPi * radius / 2, 1.0 / radius);
    for (int i = 0; i <= 10; ++i)
    {
        const double s = arc.length * i / 10.0;
        CHECK_NEAR(circle.get_xy(s)[0], arc.get_xy(s)[0], 1e-9);
        CHECK_NEAR(circle.get_xy(s)[1], arc.get_xy(s)[1], 1e-9);
    }

    // True clothoid starts at the given pose and heading.
    const Spiral clothoid(5.0, 3.0, -2.0, kPi / 6, 30.0, 0.0, 0.05);
    p = clothoid.get_xy(5.0);
    CHECK_NEAR(p[0], 3.0, 1e-6);
    CHECK_NEAR(p[1], -2.0, 1e-6);
    g = clothoid.get_grad(5.0);
    CHECK_NEAR(g[0], std::cos(kPi / 6), 1e-6);
    CHECK_NEAR(g[1], std::sin(kPi / 6), 1e-6);

    // End heading = hdg0 + L*(k0+k1)/2.
    const double end_heading = kPi / 6 + 30.0 * (0.0 + 0.05) / 2;
    g = clothoid.get_grad(35.0);
    CHECK_NEAR(g[0], std::cos(end_heading), 1e-5);
    CHECK_NEAR(g[1], std::sin(end_heading), 1e-5);
    CHECK_NEAR(norm(g), 1.0, 1e-6);

    // Arc-length parameterisation: |dP/ds| = 1 (finite difference).
    const double h = 1e-4;
    for (double s : {5.5, 12.0, 20.0, 34.5})
        CHECK_NEAR(euclDistance(clothoid.get_xy(s - h), clothoid.get_xy(s + h)) / (2 * h), 1.0, 1e-5);

    CHECK(euclDistance(clothoid.get_xy(5.0), clothoid.get_xy(35.0)) < 30.0);

    const Spiral mirrored(0.0, 0.0, 0.0, 0.0, 30.0, 0.0, -0.05);
    const Spiral original(0.0, 0.0, 0.0, 0.0, 30.0, 0.0, 0.05);
    CHECK_NEAR(mirrored.get_xy(30.0)[0], original.get_xy(30.0)[0], 1e-6);
    CHECK_NEAR(mirrored.get_xy(30.0)[1], -original.get_xy(30.0)[1], 1e-6);

    const auto samples = clothoid.approximate_linear(0.01);
    CHECK(samples.size() > 2);
    CHECK_NEAR(*samples.begin(), 5.0, 1e-9);
    CHECK_NEAR(*samples.rbegin(), 35.0, 1e-9);

    CHECK_THROWS(std::invalid_argument, clothoid.approximate_linear(0.0));
    CHECK_THROWS(std::invalid_argument, clothoid.approximate_linear(kNaN));

    const auto cloned = clothoid.clone();
    CHECK_NEAR(cloned->get_xy(35.0)[0], clothoid.get_xy(35.0)[0], 1e-12);
}

void test_param_poly3()
{
    using namespace odr;
    // u(p) = 10p, v(p) = 0, p in [0,1]: straight line of length 10.
    const ParamPoly3 straight(0.0, 1.0, 2.0, 0.0, 10.0, 0, 10, 0, 0, 0, 0, 0, 0, true);
    CHECK(straight.type == GeometryType_ParamPoly3);
    Vec2D p = straight.get_xy(0.0);
    CHECK_NEAR(p[0], 1.0, 1e-9);
    CHECK_NEAR(p[1], 2.0, 1e-9);
    p = straight.get_xy(5.0);
    CHECK_NEAR(p[0], 6.0, 1e-9);
    CHECK_NEAR(p[1], 2.0, 1e-9);
    p = straight.get_xy(10.0);
    CHECK_NEAR(p[0], 11.0, 1e-9);

    // Queries outside the segment clamp p to [0, 1].
    CHECK_NEAR(straight.get_xy(-5.0)[0], 1.0, 1e-9);
    CHECK_NEAR(straight.get_xy(50.0)[0], 11.0, 1e-9);

    // Un-normalised pRange (p in [0, length]) with u(p)=p is the same line.
    const ParamPoly3 unnormalised(0.0, 1.0, 2.0, 0.0, 10.0, 0, 1, 0, 0, 0, 0, 0, 0, false);
    for (double s : {0.0, 2.5, 5.0, 10.0})
    {
        CHECK_NEAR(unnormalised.get_xy(s)[0], straight.get_xy(s)[0], 1e-9);
        CHECK_NEAR(unnormalised.get_xy(s)[1], straight.get_xy(s)[1], 1e-9);
    }

    // Heading rotates the local (u, v) frame.
    const ParamPoly3 rotated(0.0, 0.0, 0.0, kPi / 2, 10.0, 0, 10, 0, 0, 0, 0, 0, 0, true);
    p = rotated.get_xy(10.0);
    CHECK_NEAR(p[0], 0.0, 1e-9);
    CHECK_NEAR(p[1], 10.0, 1e-9);

    // u = 10p, v = 5p^2 (normalised p = s / 12): end point (10, 5).
    const ParamPoly3 curved(0.0, 0.0, 0.0, 0.0, 12.0, 0, 10, 0, 0, 0, 0, 5, 0, true);
    p = curved.get_xy(12.0);
    CHECK_NEAR(p[0], 10.0, 1e-9);
    CHECK_NEAR(p[1], 5.0, 1e-9);
    p = curved.get_xy(6.0);
    CHECK_NEAR(p[0], 5.0, 1e-9);
    CHECK_NEAR(p[1], 1.25, 1e-9);
    // get_grad is d(xy)/ds = (du/dp, dv/dp) / length: the direction is the tangent,
    // the magnitude is only 1 when `length` equals the true arc length (consumers
    // such as Road::get_xyz normalise it).  At p = 0: (10, 0) / 12.
    const Vec2D g = curved.get_grad(0.0);
    CHECK_NEAR(g[0], 10.0 / 12.0, 1e-9);
    CHECK_NEAR(g[1], 0.0, 1e-9);
    // Gradient direction matches the finite-difference tangent.
    const double h = 1e-5;
    for (double s : {1.0, 6.0, 11.0})
    {
        const Vec2D gs = curved.get_grad(s);
        const Vec2D fd = {{(curved.get_xy(s + h)[0] - curved.get_xy(s - h)[0]) / (2 * h),
                           (curved.get_xy(s + h)[1] - curved.get_xy(s - h)[1]) / (2 * h)}};
        CHECK_NEAR(gs[0], fd[0], 1e-5);
        CHECK_NEAR(gs[1], fd[1], 1e-5);
    }

    const auto samples = curved.approximate_linear(0.01);
    CHECK(samples.size() > 2);
    CHECK_NEAR(*samples.begin(), 0.0, 1e-9);
    CHECK_NEAR(*samples.rbegin(), 12.0, 1e-9);
    CHECK_THROWS(std::invalid_argument, curved.approximate_linear(0.0));

    const auto cloned = curved.clone();
    CHECK_NEAR(cloned->get_xy(12.0)[1], 5.0, 1e-9);
}

// --------------------------------------------------------------------------
void test_poly3()
{
    using namespace odr;
    // Poly3(s0, a, b, c, d) represents a + b*ds + c*ds^2 + d*ds^3, ds = s - s0.
    const Poly3 poly(2.0, 1.0, 2.0, 3.0, 4.0);
    for (double s : {2.0, 2.5, 3.0, 5.0})
    {
        const double ds = s - 2.0;
        CHECK_NEAR(poly.get(s), 1.0 + 2.0 * ds + 3.0 * ds * ds + 4.0 * ds * ds * ds, 1e-9);
        CHECK_NEAR(poly.get_grad(s), 2.0 + 6.0 * ds + 12.0 * ds * ds, 1e-9);
    }
    CHECK(!poly.is_zero());
    CHECK(!poly.isnan());

    Poly3 negated = poly;
    negated.negate();
    CHECK_NEAR(negated.get(3.0), -poly.get(3.0), 1e-12);

    Poly3 zero = poly;
    zero.set_zero();
    CHECK(zero.is_zero());
    CHECK_NEAR(zero.get(10.0), 0.0, 0);

    Poly3 nan_poly;
    nan_poly.a = kNaN;
    CHECK(nan_poly.isnan());

    // -(s-1)^2 + 4 on [-2, 3] peaks at s = 1 with value 4.
    const Poly3 hump(0.0, 3.0, 2.0, -1.0, 0.0);
    CHECK_NEAR(hump.get_max(-2.0, 3.0), 4.0, 1e-9);
    CHECK_NEAR(hump.get_max(2.0, 3.0), hump.get(2.0), 1e-9);
    // s^3 - 3s on [-2, 2]: max = 2 (at s = -1 and s = 2).
    const Poly3 cubic(0.0, 0.0, -3.0, 0.0, 1.0);
    CHECK_NEAR(cubic.get_max(-2.0, 2.0), 2.0, 1e-9);
    CHECK_THROWS(std::invalid_argument, poly.get_max(3.0, 2.0));

    const Poly3 linear(0.0, 0.0, 1.0, 0.0, 0.0);
    CHECK(linear.approximate_linear(0.01, 0.0, 10.0).size() == 2);
    const Poly3 quad(0.0, 0.0, 0.0, 1.0, 0.0);
    const auto  quad_samples = quad.approximate_linear(0.01, 0.0, 10.0);
    CHECK(quad_samples.size() > 2);
    CHECK_NEAR(*quad_samples.begin(), 0.0, 1e-12);
    CHECK_NEAR(*quad_samples.rbegin(), 10.0, 1e-9);
    const Poly3 cub(0.0, 0.0, 0.0, 0.0, 0.01);
    const auto  cub_samples = cub.approximate_linear(0.01, 0.0, 10.0);
    CHECK(cub_samples.size() > 2);
    CHECK_NEAR(*cub_samples.rbegin(), 10.0, 1e-9);
    CHECK(quad.approximate_linear(0.01, 3.0, 3.0).empty());

    CHECK_THROWS(std::invalid_argument, quad.approximate_linear(0.0, 0.0, 1.0));
    CHECK_THROWS(std::invalid_argument, quad.approximate_linear(0.1, 1.0, 0.0));
    CHECK_THROWS(std::invalid_argument, nan_poly.approximate_linear(0.1, 0.0, 1.0));
}

void test_cubic_spline()
{
    using namespace odr;
    CubicSpline empty;
    CHECK(empty.empty());
    CHECK(empty.size() == 0);
    CHECK_NEAR(empty.get(1.0), 0.0, 0);
    CHECK_NEAR(empty.get(1.0, 7.5), 7.5, 0);
    CHECK_NEAR(empty.get_max(0.0, 1.0), 0.0, 0);
    CHECK(empty.approximate_linear(0.1, 0.0, 1.0).empty());

    // 1 for s in [0, 10), then 1 + 2*(s-10).
    CubicSpline spline;
    spline.s0_to_poly[0.0] = Poly3(0.0, 1.0, 0.0, 0.0, 0.0);
    spline.s0_to_poly[10.0] = Poly3(10.0, 1.0, 2.0, 0.0, 0.0);
    CHECK(!spline.empty());
    CHECK(spline.size() == 2);
    CHECK_NEAR(spline.get(5.0), 1.0, 1e-12);
    CHECK_NEAR(spline.get(10.0), 1.0, 1e-12);
    CHECK_NEAR(spline.get(12.0), 5.0, 1e-12);
    CHECK_NEAR(spline.get_grad(5.0), 0.0, 1e-12);
    CHECK_NEAR(spline.get_grad(12.0), 2.0, 1e-12);

    CHECK_NEAR(spline.get(-5.0), 1.0, 1e-12);
    CHECK_NEAR(spline.get(-5.0, 99.0, false), 99.0, 1e-12);

    CHECK_NEAR(spline.get_max(0.0, 5.0), 1.0, 1e-12);
    CHECK_NEAR(spline.get_max(0.0, 20.0), 21.0, 1e-9);
    CHECK_NEAR(spline.get_max(12.0, 12.0), spline.get(12.0), 1e-12);
    CHECK_THROWS(std::invalid_argument, spline.get_max(5.0, 1.0));
    CHECK_THROWS(std::invalid_argument, spline.get_max(kNaN, 1.0));

    const CubicSpline neg = spline.negate();
    for (double s : {0.0, 5.0, 12.0, 20.0})
        CHECK_NEAR(neg.get(s), -spline.get(s), 1e-12);
    const CubicSpline doubled = spline.add(spline);
    for (double s : {0.0, 5.0, 12.0, 20.0})
        CHECK_NEAR(doubled.get(s), 2 * spline.get(s), 1e-9);

    CubicSpline offset;
    offset.s0_to_poly[0.0] = Poly3(0.0, 10.0, 0.0, 0.0, 0.0);
    const CubicSpline sum = spline.add(offset);
    CHECK_NEAR(sum.get(5.0), 11.0, 1e-9);
    CHECK_NEAR(sum.get(12.0), 15.0, 1e-9);

    const auto samples = spline.approximate_linear(0.01, 0.0, 20.0);
    CHECK(samples.count(0.0) == 1);
    CHECK(samples.count(10.0) == 1);
    CHECK(samples.count(20.0) == 1);

    CHECK_THROWS(std::invalid_argument, spline.approximate_linear(-1.0, 0.0, 1.0));
    CHECK_THROWS(std::invalid_argument, spline.approximate_linear(0.1, 2.0, 1.0));
}

void test_cubic_bezier()
{
    using namespace odr;
    const std::array<Vec1D, 4> straight_coeffs = {{{0.0}, {10.0}, {0.0}, {0.0}}};
    const CubicBezier1D        straight(CubicBezier1D::get_control_points(straight_coeffs));
    CHECK_NEAR(straight.get(0.0)[0], 0.0, 1e-12);
    CHECK_NEAR(straight.get(0.5)[0], 5.0, 1e-12);
    CHECK_NEAR(straight.get(1.0)[0], 10.0, 1e-12);
    const auto straight_p = straight.approximate_linear(0.01);
    CHECK(straight_p.size() >= 2);
    CHECK_NEAR(*straight_p.begin(), 0.0, 1e-12);
    CHECK_NEAR(*straight_p.rbegin(), 1.0, 1e-12);
    // Every sample of a straight curve lies on it: value == 10 * p.
    for (const double p : straight_p)
        CHECK_NEAR(straight.get(p)[0], 10.0 * p, 1e-9);

    // Smooth-step 3p^2 - 2p^3.
    const std::array<Vec1D, 4> smooth_coeffs = {{{0.0}, {0.0}, {3.0}, {-2.0}}};
    const CubicBezier1D        smooth(CubicBezier1D::get_control_points(smooth_coeffs));
    CHECK_NEAR(smooth.get(0.0)[0], 0.0, 1e-12);
    CHECK_NEAR(smooth.get(0.5)[0], 0.5, 1e-12);
    CHECK_NEAR(smooth.get(1.0)[0], 1.0, 1e-12);
    const auto p_vals = smooth.approximate_linear(0.001);
    CHECK(p_vals.size() > 2);
    CHECK_NEAR(*p_vals.begin(), 0.0, 1e-12);
    CHECK_NEAR(*p_vals.rbegin(), 1.0, 1e-12);
}

// --------------------------------------------------------------------------
std::unique_ptr<odr::RefLine> make_l_shaped_refline()
{
    // 10 m east, then a left-turning quarter circle of radius 10.
    auto ref = std::make_unique<odr::RefLine>("road", 10.0 + kPi * 10.0 / 2);
    ref->s0_to_geometry[0.0] = std::make_unique<odr::Line>(0.0, 0.0, 0.0, 0.0, 10.0);
    ref->s0_to_geometry[10.0] = std::make_unique<odr::Arc>(10.0, 10.0, 0.0, 0.0, kPi * 10.0 / 2, 0.1);
    return ref;
}

void test_refline()
{
    using namespace odr;
    const auto ref = make_l_shaped_refline();

    CHECK(ref->road_id == "road");
    CHECK(ref->get_geometries().size() == 2);

    CHECK_NEAR(ref->get_geometry_s0(0.0), 0.0, 0);
    CHECK_NEAR(ref->get_geometry_s0(9.999), 0.0, 0);
    CHECK_NEAR(ref->get_geometry_s0(10.0), 10.0, 0);
    CHECK_NEAR(ref->get_geometry_s0(20.0), 10.0, 0);
    CHECK(std::isnan(ref->get_geometry_s0(ref->length + 1.0)));
    CHECK(std::isnan(ref->get_geometry_s0(-1.0)));
    CHECK(std::isnan(ref->get_geometry_s0(kNaN)));
    CHECK(ref->get_geometry(5.0) != nullptr);
    CHECK(ref->get_geometry(5.0)->type == GeometryType_Line);
    CHECK(ref->get_geometry(15.0)->type == GeometryType_Arc);
    CHECK(ref->get_geometry(1e6) == nullptr);

    Vec3D p = ref->get_xyz(5.0);
    CHECK_NEAR(p[0], 5.0, 1e-9);
    CHECK_NEAR(p[1], 0.0, 1e-9);
    CHECK_NEAR(p[2], 0.0, 1e-9);
    p = ref->get_xyz(ref->length);
    CHECK_NEAR(p[0], 20.0, 1e-9);
    CHECK_NEAR(p[1], 10.0, 1e-9);

    p = ref->get_xyz(-100.0);
    CHECK(std::isnan(p[0]) && std::isnan(p[1]));
    const Vec3D g_out = ref->get_grad(-100.0);
    CHECK(std::isnan(g_out[0]) && std::isnan(g_out[1]));

    auto elevated = make_l_shaped_refline();
    elevated->elevation_profile.s0_to_poly[0.0] = Poly3(0.0, 1.0, 0.1, 0.0, 0.0);
    CHECK_NEAR(elevated->get_xyz(5.0)[2], 1.5, 1e-9);
    CHECK_NEAR(elevated->get_grad(5.0)[2], 0.1, 1e-9);

    const Vec3D g = ref->get_grad(5.0);
    CHECK_NEAR(g[0], 1.0, 1e-9);
    CHECK_NEAR(g[1], 0.0, 1e-9);

    // Matching: world point -> closest s on the reference line.
    CHECK_NEAR(ref->match(4.0, 3.0), 4.0, 0.05);
    CHECK_NEAR(ref->match(4.0, -3.0), 4.0, 0.05);
    CHECK_NEAR(ref->match(20.0, 10.0), ref->length, 0.05);
    CHECK(std::isnan(ref->match(kNaN, 0.0)));
    CHECK(std::isnan(ref->match(0.0, kInf)));
    CHECK(std::isnan(RefLine("empty", 10.0).match(0.0, 0.0)));

    const auto samples = ref->approximate_linear(0.01, 0.0, ref->length);
    CHECK(samples.count(0.0) == 1);
    CHECK(samples.count(ref->length) == 1);
    CHECK(samples.size() > 4);
    const auto sub = ref->approximate_linear(0.01, 2.0, 5.0);
    CHECK(sub.size() == 2);
    CHECK_NEAR(*sub.begin(), 2.0, 0);
    CHECK_NEAR(*sub.rbegin(), 5.0, 0);

    const Line3D line = ref->get_line(0.0, ref->length, 0.01);
    CHECK(line.size() == samples.size());
    CHECK_NEAR(line.front()[0], 0.0, 1e-9);
    CHECK_NEAR(line.back()[0], 20.0, 1e-9);
    CHECK_NEAR(line.back()[1], 10.0, 1e-9);

    CHECK(ref->approximate_linear(0.01, 3.0, 3.0).empty());
    CHECK_THROWS(std::invalid_argument, ref->approximate_linear(0.0, 0.0, 1.0));
    CHECK_THROWS(std::invalid_argument, ref->approximate_linear(0.1, 5.0, 1.0));
    CHECK_THROWS(std::invalid_argument, ref->approximate_linear(0.1, kNaN, 1.0));
    CHECK_THROWS(std::runtime_error, ref->approximate_linear(0.1, 0.0, ref->length + 50.0));

    RefLine gap("gap", 30.0);
    gap.s0_to_geometry[0.0] = std::make_unique<Line>(0.0, 0.0, 0.0, 0.0, 10.0);
    gap.s0_to_geometry[20.0] = std::make_unique<Line>(20.0, 20.0, 0.0, 0.0, 10.0);
    CHECK_THROWS(std::runtime_error, gap.approximate_linear(0.1, 0.0, 30.0));

    // Copy constructor deep-copies geometries.
    const RefLine copy(*ref);
    CHECK(copy.s0_to_geometry.size() == ref->s0_to_geometry.size());
    CHECK(copy.get_geometry(5.0) != ref->get_geometry(5.0));
    CHECK_NEAR(copy.get_xyz(15.0)[0], ref->get_xyz(15.0)[0], 1e-12);
    CHECK_NEAR(copy.get_xyz(15.0)[1], ref->get_xyz(15.0)[1], 1e-12);
}

} // namespace

int main()
{
    test_vector_math();
    test_golden_section_search();
    test_line();
    test_arc();
    test_spiral();
    test_param_poly3();
    test_poly3();
    test_cubic_spline();
    test_cubic_bezier();
    test_refline();

    return newmap_test::finish("geometry_unit_test");
}
