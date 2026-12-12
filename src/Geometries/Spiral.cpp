#include "Geometries/Spiral.h"
#include "Geometries/RoadGeometry.h"
#include "Geometries/Spiral/odrSpiral.h"
#include "Math.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

namespace odr
{

Spiral::Spiral(double s0, double x0, double y0, double hdg0, double length, double curv_start, double curv_end) :
    RoadGeometry(s0, x0, y0, hdg0, length, GeometryType_Spiral), curv_start(curv_start), curv_end(curv_end)
{
    if (length > 0)
        this->c_dot = (curv_end - curv_start) / length;

    if (std::abs(c_dot) > std::numeric_limits<double>::epsilon())
    {
        this->s_start = curv_start / c_dot;
        this->s_end = curv_end / c_dot;
        s0_spiral = curv_start / c_dot;
        odrSpiral(s0_spiral, c_dot, &x0_spiral, &y0_spiral, &a0_spiral);
    }
}

std::unique_ptr<RoadGeometry> Spiral::clone() const { return std::make_unique<Spiral>(*this); }

Vec2D Spiral::get_xy(double s) const
{
    if (std::abs(c_dot) <= std::numeric_limits<double>::epsilon())
    {
        const double ds = s - s0;
        if (std::abs(curv_start) <= std::numeric_limits<double>::epsilon())
            return Vec2D{x0 + std::cos(hdg0) * ds, y0 + std::sin(hdg0) * ds};

        const double angle_at_s = ds * curv_start - M_PI / 2;
        const double radius = 1.0 / curv_start;
        return Vec2D{radius * (std::cos(hdg0 + angle_at_s) - std::sin(hdg0)) + x0,
                     radius * (std::sin(hdg0 + angle_at_s) + std::cos(hdg0)) + y0};
    }

    double xs_spiral, ys_spiral, as_spiral;
    odrSpiral(s - s0 + s0_spiral, c_dot, &xs_spiral, &ys_spiral, &as_spiral);

    const double hdg = hdg0 - a0_spiral;
    const double xt = (std::cos(hdg) * (xs_spiral - x0_spiral)) - (std::sin(hdg) * (ys_spiral - y0_spiral)) + x0;
    const double yt = (std::sin(hdg) * (xs_spiral - x0_spiral)) + (std::cos(hdg) * (ys_spiral - y0_spiral)) + y0;
    return Vec2D{xt, yt};
}

Vec2D Spiral::get_grad(double s) const
{
    if (std::abs(c_dot) <= std::numeric_limits<double>::epsilon())
    {
        const double hdg = hdg0 + curv_start * (s - s0);
        return {{std::cos(hdg), std::sin(hdg)}};
    }

    double xs_spiral, ys_spiral, as_spiral;
    odrSpiral(s - s0 + s0_spiral, c_dot, &xs_spiral, &ys_spiral, &as_spiral);
    const double hdg = as_spiral + hdg0 - a0_spiral;
    const double dx = std::cos(hdg);
    const double dy = std::sin(hdg);
    return {{dx, dy}};
}

std::set<double> Spiral::approximate_linear(double eps) const
{
    if (!std::isfinite(eps) || eps <= 0)
        throw std::invalid_argument("Spiral::approximate_linear requires a finite eps > 0");
    if (!std::isfinite(length) || length <= 0)
        throw std::invalid_argument("Spiral::approximate_linear requires a finite length > 0");
    if (!std::isfinite(curv_start) || !std::isfinite(curv_end) ||
        !std::isfinite(c_dot))
        throw std::invalid_argument("Spiral::approximate_linear requires finite curvature");

    auto distance_to_chord = [](const Vec2D& point, const Vec2D& chord_start, const Vec2D& chord_end)
    {
        const double dx = chord_end[0] - chord_start[0];
        const double dy = chord_end[1] - chord_start[1];
        const double chord_length = std::hypot(dx, dy);
        if (chord_length <= std::numeric_limits<double>::epsilon())
            return std::hypot(point[0] - chord_start[0], point[1] - chord_start[1]);
        return std::abs(dx * (chord_start[1] - point[1]) - (chord_start[0] - point[0]) * dy) / chord_length;
    };

    std::set<double> s_vals{s0};
    std::size_t subdivision_count = 0;
    constexpr std::size_t kMaximumSubdivisions = 1000000;
    std::function<void(double, const Vec2D&, double, const Vec2D&, unsigned int)> subdivide;
    subdivide = [&](double s_a, const Vec2D& p_a, double s_b, const Vec2D& p_b, unsigned int depth)
    {
        if (++subdivision_count > kMaximumSubdivisions)
            throw std::length_error("Spiral approximation exceeds the sample limit");
        const double ds = s_b - s_a;
        const double s_q1 = s_a + 0.25 * ds;
        const double s_mid = s_a + 0.50 * ds;
        const double s_q3 = s_a + 0.75 * ds;
        const Vec2D  p_q1 = this->get_xy(s_q1);
        const Vec2D  p_mid = this->get_xy(s_mid);
        const Vec2D  p_q3 = this->get_xy(s_q3);
        for (const Vec2D& point : {p_a, p_b, p_q1, p_mid, p_q3})
            if (!std::isfinite(point[0]) || !std::isfinite(point[1]))
                throw std::invalid_argument("Spiral approximation produced non-finite coordinates");
        const double deviation = std::max(distance_to_chord(p_q1, p_a, p_b),
                                          std::max(distance_to_chord(p_mid, p_a, p_b), distance_to_chord(p_q3, p_a, p_b)));
        if (!std::isfinite(deviation))
            throw std::invalid_argument("Spiral approximation produced non-finite deviation");

        if (deviation <= eps || depth >= 30 || ds <= 1e-9)
        {
            s_vals.insert(s_b);
            return;
        }

        subdivide(s_a, p_a, s_mid, p_mid, depth + 1);
        subdivide(s_mid, p_mid, s_b, p_b, depth + 1);
    };

    subdivide(s0, this->get_xy(s0), s0 + length, this->get_xy(s0 + length), 0);

    return s_vals;
}

} // namespace odr
