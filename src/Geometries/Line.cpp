#include "Geometries/Line.h"
#include "Geometries/RoadGeometry.h"
#include "Math.hpp"

#include <cmath>
#include <stdexcept>

namespace odr
{

Line::Line(double s0, double x0, double y0, double hdg0, double length) : RoadGeometry(s0, x0, y0, hdg0, length, GeometryType_Line) {}

std::unique_ptr<RoadGeometry> Line::clone() const { return std::make_unique<Line>(*this); }

Vec2D Line::get_xy(double s) const
{
    const double x = (std::cos(hdg0) * (s - s0)) + x0;
    const double y = (std::sin(hdg0) * (s - s0)) + y0;
    return Vec2D{x, y};
}

Vec2D Line::get_grad(double) const { return {{std::cos(hdg0), std::sin(hdg0)}}; }

std::set<double> Line::approximate_linear(double eps) const
{
    if (!std::isfinite(eps) || eps <= 0)
        throw std::invalid_argument("Line::approximate_linear requires a finite eps > 0");
    if (!std::isfinite(length) || length <= 0)
        throw std::invalid_argument("Line::approximate_linear requires a finite length > 0");
    return {s0, s0 + length};
}

} // namespace odr
