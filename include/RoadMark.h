#pragma once
#include "Utils.hpp"
#include "XmlNode.h"

#include <functional>
#include <set>
#include <string>

namespace odr
{
const double ROADMARK_WEIGHT_STANDARD_WIDTH = 0.12;
const double ROADMARK_WEIGHT_BOLD_WIDTH = 0.25;

struct RoadMarksLine : public XmlNode
{
    RoadMarksLine(std::string road_id,
                  double      lanesection_s0,
                  int         lane_id,
                  double      group_s0,
                  double      width,
                  double      length,
                  double      space,
                  double      t_offset,
                  double      s_offset,
                  std::string name,
                  std::string rule);

    std::string road_id = "";
    double      lanesection_s0 = 0;
    int         lane_id = 0;
    double      group_s0 = 0;

    double width = -1;
    double length = 0;
    double space = 0;
    double t_offset = 0;
    double s_offset = 0;

    std::string name = "";
    std::string rule = "";
};

struct RoadMarksLineLess
{
    bool operator()(const RoadMarksLine& lhs, const RoadMarksLine& rhs) const
    {
        return compare_class_members(lhs, rhs, std::less<void>(),
                                     &RoadMarksLine::road_id,
                                     &RoadMarksLine::lanesection_s0,
                                     &RoadMarksLine::lane_id,
                                     &RoadMarksLine::group_s0,
                                     &RoadMarksLine::width,
                                     &RoadMarksLine::length,
                                     &RoadMarksLine::space,
                                     &RoadMarksLine::t_offset,
                                     &RoadMarksLine::s_offset,
                                     &RoadMarksLine::name,
                                     &RoadMarksLine::rule);
    }
};

} // namespace odr

namespace std
{
template<>
struct less<odr::RoadMarksLine> : odr::RoadMarksLineLess
{
};
} // namespace std

namespace odr
{

struct RoadMarkGroup : public XmlNode
{
    RoadMarkGroup(std::string road_id,
                  double      lanesection_s0,
                  int         lane_id,
                  double      width,
                  double      height,
                  double      s_offset,
                  std::string type,
                  std::string weight,
                  std::string color,
                  std::string material,
                  std::string lane_change);

    std::string road_id = "";
    double      lanesection_s0 = 0;
    int         lane_id = 0;

    double width = -1;
    double height = 0;
    double s_offset = 0;

    std::string type = "";
    std::string weight = "";
    std::string color = "";
    std::string material = "";
    std::string lane_change = "";

    std::set<RoadMarksLine, RoadMarksLineLess> roadmark_lines;
};

struct RoadMarkGroupLess
{
    bool operator()(const RoadMarkGroup& lhs, const RoadMarkGroup& rhs) const
    {
        return compare_class_members(lhs, rhs, std::less<void>(),
                                     &RoadMarkGroup::road_id,
                                     &RoadMarkGroup::lanesection_s0,
                                     &RoadMarkGroup::lane_id,
                                     &RoadMarkGroup::s_offset,
                                     &RoadMarkGroup::width,
                                     &RoadMarkGroup::height,
                                     &RoadMarkGroup::type,
                                     &RoadMarkGroup::weight,
                                     &RoadMarkGroup::color,
                                     &RoadMarkGroup::material,
                                     &RoadMarkGroup::lane_change);
    }
};

} // namespace odr

namespace std
{
template<>
struct less<odr::RoadMarkGroup> : odr::RoadMarkGroupLess
{
};
} // namespace std

namespace odr
{

struct RoadMark
{
    RoadMark(std::string road_id,
             double      lanesection_s0,
             int         lane_id,
             double      group_s0,
             double      s_start,
             double      s_end,
             double      t_offset,
             double      width,
             std::string type);

    std::string road_id = "";
    double      lanesection_s0 = 0;
    int         lane_id = 0;
    double      group_s0 = 0;

    double s_start = 0;
    double s_end = 0;
    double t_offset = 0;
    double width = 0;

    std::string type = "";
};

} // namespace odr

