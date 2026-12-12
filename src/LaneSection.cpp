#include "LaneSection.h"
#include "Geometries/CubicSpline.h"
#include "Utils.hpp"

#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace odr
{
LaneSection::LaneSection(std::string road_id, double s0) : road_id(road_id), s0(s0) {}

std::vector<Lane> LaneSection::get_lanes() const { return get_map_values(this->id_to_lane); }

int LaneSection::get_lane_id(const double s, const double t) const
{
    if (!std::isfinite(s) || !std::isfinite(t))
        throw std::invalid_argument("LaneSection::get_lane_id requires finite s and t");

    const auto center_iter = this->id_to_lane.find(0);
    if (center_iter == this->id_to_lane.end())
        throw std::runtime_error("lane section does not contain center lane 0");

    const double center_t = center_iter->second.outer_border.get(s);
    if (center_t == t) // exactly on lane #0
        return 0;

    if (t > center_t)
    {
        int outermost_lane_id = 0;
        for (auto lane_iter = std::next(center_iter); lane_iter != this->id_to_lane.end(); ++lane_iter)
        {
            if (lane_iter->first <= 0)
                continue;
            outermost_lane_id = lane_iter->first;
            if (t <= lane_iter->second.outer_border.get(s))
                return lane_iter->first;
        }
        return outermost_lane_id;
    }

    int outermost_lane_id = 0;
    auto lane_iter = center_iter;
    while (lane_iter != this->id_to_lane.begin())
    {
        --lane_iter;
        if (lane_iter->first >= 0)
            continue;
        outermost_lane_id = lane_iter->first;
        if (t >= lane_iter->second.outer_border.get(s))
            return lane_iter->first;
    }
    return outermost_lane_id;
}

Lane LaneSection::get_lane(const int id) const { return this->id_to_lane.at(id); }

Lane LaneSection::get_lane(const double s, const double t) const { return this->id_to_lane.at(this->get_lane_id(s, t)); }

} // namespace odr
