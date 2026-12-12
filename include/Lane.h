#pragma once
#include "Geometries/CubicSpline.h"
#include "RoadMark.h"
#include "XmlNode.h"

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace odr
{

struct HeightOffset
{
    HeightOffset(double inner, double outer);

    double inner = 0;
    double outer = 0;
};

struct LaneKey
{
    LaneKey(std::string road_id, double lanesection_s0, int lane_id);
    std::string to_string() const;

    std::string road_id = "";
    double      lanesection_s0 = 0;
    int         lane_id = 0;
};

struct LaneKeyLess
{
    bool operator()(const LaneKey& lhs, const LaneKey& rhs) const
    {
        if (lhs.road_id != rhs.road_id)
            return lhs.road_id < rhs.road_id;
        if (lhs.lanesection_s0 != rhs.lanesection_s0)
            return lhs.lanesection_s0 < rhs.lanesection_s0;
        return lhs.lane_id < rhs.lane_id;
    }
};

} // namespace odr

namespace std
{
// Retain the original public comparator for callers that explicitly request
// std::less<LaneKey>; ordered containers use LaneKeyLess above so their type
// does not depend on specialization visibility at the point of inclusion.
template<>
struct less<odr::LaneKey> : odr::LaneKeyLess
{
};
} // namespace std

namespace odr
{

struct Lane : public XmlNode
{
    Lane(std::string road_id, double lanesection_s0, int id, bool level, std::string type);

    std::vector<RoadMark> get_roadmarks(const double s_start, const double s_end) const;

    LaneKey     key;
    int         id;
    bool        level = false;
    int         predecessor = 0;
    int         successor = 0;
    std::string type = "";

    CubicSpline lane_width;
    // Absolute outer t-border as defined by OpenDRIVE <border> records.
    // If both width and border are present, lane_width takes precedence.
    CubicSpline lane_border;
    CubicSpline outer_border;

    std::map<double, HeightOffset> s_to_height_offset;
    std::set<RoadMarkGroup, RoadMarkGroupLess> roadmark_groups;
};

} // namespace odr

namespace std
{
template<>
struct hash<odr::LaneKey>
{
    size_t operator()(const odr::LaneKey& key) const
    {
        return ((hash<string>()(key.road_id) ^ (hash<double>()(key.lanesection_s0) << 1)) >> 1) ^ (hash<int>()(key.lane_id) << 1);
    }
};

template<>
struct equal_to<odr::LaneKey>
{
    bool operator()(const odr::LaneKey& lhs, const odr::LaneKey& rhs) const
    {
        return (lhs.road_id == rhs.road_id) && (lhs.lanesection_s0 == rhs.lanesection_s0) && (lhs.lane_id == rhs.lane_id);
    }
};

} // namespace std
