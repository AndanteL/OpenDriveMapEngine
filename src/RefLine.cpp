#include "RefLine.h"
#include "Geometries/RoadGeometry.h"
#include "Math.hpp"
#include "Utils.hpp"

#include <cmath>
#include <functional>
#include <iterator>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace odr
{
RefLine::RefLine(std::string road_id, double length) : road_id(road_id), length(length) {}

RefLine::RefLine(const RefLine& other) : road_id(other.road_id), length(other.length), elevation_profile(other.elevation_profile)
{
    for (const auto& s0_geometry : other.s0_to_geometry)
        this->s0_to_geometry.emplace(s0_geometry.first, s0_geometry.second->clone());
}

std::set<const RoadGeometry*> RefLine::get_geometries() const
{
    std::set<const RoadGeometry*> geometries;
    for (const auto& s0_geometry : this->s0_to_geometry)
        geometries.insert(s0_geometry.second.get());
    return geometries;
}

std::set<RoadGeometry*> RefLine::get_geometries()
{
    std::set<RoadGeometry*> geometries;
    for (auto& s0_geometry : this->s0_to_geometry)
        geometries.insert(s0_geometry.second.get());
    return geometries;
}

double RefLine::get_geometry_s0(const double s) const
{
    if (!std::isfinite(s) || this->s0_to_geometry.empty())
        return NAN;
    auto target_geom_iter = this->s0_to_geometry.upper_bound(s);
    if (target_geom_iter != s0_to_geometry.begin())
        target_geom_iter--;
    const RoadGeometry& geometry = *target_geom_iter->second;
    const double        boundary_tolerance = 1e-7;
    if (s < geometry.s0 - boundary_tolerance || s > geometry.s0 + geometry.length + boundary_tolerance)
        return NAN;
    return target_geom_iter->first;
}

const RoadGeometry* RefLine::get_geometry(const double s) const
{
    const double geom_s0 = this->get_geometry_s0(s);
    if (std::isnan(geom_s0))
        return nullptr;
    return this->s0_to_geometry.at(geom_s0).get();
}

RoadGeometry* RefLine::get_geometry(const double s)
{
    RoadGeometry* road_geometry = const_cast<RoadGeometry*>(static_cast<const RefLine&>(*this).get_geometry(s));
    return road_geometry;
}

Vec3D RefLine::get_xyz(const double s) const
{
    const RoadGeometry* geom = this->get_geometry(s);

    Vec2D pt_xy{NAN, NAN};
    if (geom)
        pt_xy = geom->get_xy(s);

    return Vec3D{pt_xy[0], pt_xy[1], this->elevation_profile.get(s)};
}

Vec3D RefLine::get_grad(const double s) const
{
    const RoadGeometry* geom = this->get_geometry(s);

    Vec2D d_xy{NAN, NAN};
    if (geom)
        d_xy = geom->get_grad(s);

    return Vec3D{d_xy[0], d_xy[1], this->elevation_profile.get_grad(s)};
}

double RefLine::match(const double x, const double y) const
{
    if (this->s0_to_geometry.empty() || !std::isfinite(length) || length < 0 || !std::isfinite(x) || !std::isfinite(y))
        return NAN;

    std::function<double(double)> f_dist = [&](const double s)
    {
        const Vec3D pt = this->get_xyz(s);
        return euclDistance(Vec2D{pt[0], pt[1]}, {x, y});
    };
    return golden_section_search<double>(f_dist, 0.0, length, 1e-2);
}

Line3D RefLine::get_line(const double s_start, const double s_end, const double eps) const
{
    std::set<double> s_vals = this->approximate_linear(eps, s_start, s_end);

    Line3D out_line;
    for (const double& s : s_vals)
        out_line.push_back(this->get_xyz(s));
    return out_line;
}

std::set<double> RefLine::approximate_linear(const double eps, const double s_start, const double s_end) const
{
    if (!std::isfinite(eps) || eps <= 0)
        throw std::invalid_argument("RefLine::approximate_linear requires a finite eps > 0");
    if (!std::isfinite(s_start) || !std::isfinite(s_end) || s_end < s_start)
        throw std::invalid_argument("RefLine::approximate_linear requires finite s_start <= s_end");
    if ((s_start == s_end) || this->s0_to_geometry.empty())
        return {};

    auto s_start_geom_iter = this->s0_to_geometry.upper_bound(s_start);
    if (s_start_geom_iter != s0_to_geometry.begin())
        s_start_geom_iter--;

    std::set<double> s_vals{s_start, s_end};
    double           covered_until = s_start;
    const double     continuity_tolerance = 1e-7;
    for (auto s0_geom_iter = s_start_geom_iter; s0_geom_iter != this->s0_to_geometry.end() && covered_until < s_end; ++s0_geom_iter)
    {
        const RoadGeometry& geometry = *s0_geom_iter->second;
        const double        geometry_end = geometry.s0 + geometry.length;
        if (geometry_end < covered_until)
            continue;
        if (geometry.s0 > covered_until + continuity_tolerance)
            throw std::runtime_error("reference-line geometry contains an s-gap");

        const std::set<double> s_vals_geom = s0_geom_iter->second->approximate_linear(eps);
        if (s_vals_geom.size() < 2)
            throw std::runtime_error("expected at least two sample points");
        for (const double& s : s_vals_geom)
        {
            if (s > s_start && s < s_end)
                s_vals.insert(s);
        }
        covered_until = std::max(covered_until, geometry_end);
    }
    if (covered_until + continuity_tolerance < s_end)
        throw std::runtime_error("reference-line geometry does not cover requested s-range");

    std::set<double> s_vals_elevation = this->elevation_profile.approximate_linear(eps, s_start, s_end);
    for (const double& s : s_vals_elevation)
    {
        if (s > s_start && s < s_end)
            s_vals.insert(s);
    }
    return s_vals;
}

} // namespace odr
