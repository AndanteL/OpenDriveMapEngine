#include "Geometries/Arc.h"
#include "Geometries/RoadGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace odr
{
Arc::Arc(double s0, double x0, double y0, double hdg0, double length, double curvature) :
    RoadGeometry(s0, x0, y0, hdg0, length, GeometryType_Arc), curvature(curvature)
{
}

std::unique_ptr<RoadGeometry> Arc::clone() const { return std::make_unique<Arc>(*this); }

Vec2D Arc::get_xy(double s) const
{
    if (std::abs(curvature) <= std::numeric_limits<double>::epsilon())
        return Vec2D{x0 + std::cos(hdg0) * (s - s0), y0 + std::sin(hdg0) * (s - s0)};

    const double angle_at_s = (s - s0) * curvature - M_PI / 2;
    const double r = 1 / curvature;
    const double xs = r * (std::cos(hdg0 + angle_at_s) - std::sin(hdg0)) + x0;
    const double ys = r * (std::sin(hdg0 + angle_at_s) + std::cos(hdg0)) + y0;
    return Vec2D{xs, ys};
}

Vec2D Arc::get_grad(double s) const
{
    const double dx = std::sin((M_PI / 2) - curvature * (s - s0) - hdg0);
    const double dy = std::cos((M_PI / 2) - curvature * (s - s0) - hdg0);
    return {{dx, dy}};
}

std::set<double> Arc::approximate_linear(double eps) const
{
    if (!std::isfinite(eps) || eps <= 0)
        throw std::invalid_argument("Arc::approximate_linear requires a finite eps > 0");
    if (!std::isfinite(length) || length <= 0)
        throw std::invalid_argument("Arc::approximate_linear requires a finite length > 0");
    if (!std::isfinite(curvature))
        throw std::invalid_argument("Arc::approximate_linear requires finite curvature");

    const double abs_curvature = std::abs(this->curvature);
    if (abs_curvature <= std::numeric_limits<double>::epsilon())
        return {s0, s0 + length};

    const double total_angle = abs_curvature * length;
    if (!std::isfinite(total_angle))
        throw std::length_error("Arc approximation angle is not representable");
    double       max_segment_angle = total_angle;
    const double relative_error = eps * abs_curvature; // eps / radius
    if (relative_error < 2.0)
    {
        const double acos_argument = std::max(-1.0, std::min(1.0, 1.0 - relative_error));
        max_segment_angle = 2.0 * std::acos(acos_argument);
    }

    const double required_segments =
        std::ceil(total_angle / std::max(max_segment_angle, 1e-12));
    constexpr double kMaximumSegments = 1000000.0;
    if (!std::isfinite(required_segments) || required_segments > kMaximumSegments)
        throw std::length_error("Arc approximation exceeds the sample limit");
    const std::size_t segment_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(required_segments));
    std::set<double> s_vals;
    for (std::size_t idx = 0; idx <= segment_count; ++idx)
        s_vals.insert(s0 + length * static_cast<double>(idx) / static_cast<double>(segment_count));

    return s_vals;
}

} // namespace odr
