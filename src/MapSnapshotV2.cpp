#include "MapSnapshotV2.h"

#include "Geometries/CubicSpline.h"
#include "Lane.h"
#include "LaneSection.h"
#include "LaneTopology.h"
#include "OpenDriveMap.h"
#include "Road.h"
#include "RoadMark.h"
#include "RoadObject.h"
#include "RoadSignal.h"
#include "RoutingGraph.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <type_traits>
#include <unordered_map>

namespace newmap
{
namespace v2
{
namespace
{

bool Fail(std::string* error, const std::string& message)
{
    if (error != nullptr)
        *error = message;
    return false;
}

bool CheckedMultiply(const std::size_t lhs, const std::size_t rhs, std::size_t* result)
{
    if (result == nullptr || (rhs != 0U && lhs > std::numeric_limits<std::size_t>::max() / rhs))
        return false;
    *result = lhs * rhs;
    return true;
}

bool CheckedAdd(const std::size_t lhs, const std::size_t rhs, std::size_t* result)
{
    if (result == nullptr || lhs > std::numeric_limits<std::size_t>::max() - rhs)
        return false;
    *result = lhs + rhs;
    return true;
}

bool RangeFits(const std::uint32_t first, const std::uint32_t count, const std::size_t total,
               const char* name, std::string* error)
{
    if (static_cast<std::size_t>(first) > total ||
        static_cast<std::size_t>(count) > total - static_cast<std::size_t>(first))
        return Fail(error, std::string("V2 ") + name + " range exceeds its record array");
    return true;
}

bool RefValid(const StringRef& ref, const std::size_t string_size)
{
    return ref.offset <= string_size && ref.size <= string_size - ref.offset;
}

bool RefString(const std::vector<std::uint8_t>& strings, const StringRef& ref, std::string* value)
{
    if (value == nullptr || !RefValid(ref, strings.size()))
        return false;
    value->assign(reinterpret_cast<const char*>(strings.data() + ref.offset),
                  static_cast<std::size_t>(ref.size));
    return true;
}

bool Finite(const double value)
{
    return std::isfinite(value);
}

bool PointFinite(const PointRecord& point)
{
    return Finite(point.x) && Finite(point.y) && Finite(point.z) &&
           Finite(point.s) && Finite(point.t);
}

double SpeedKmh(const odr::Road& road, const double s)
{
    if (road.s_to_speed.empty())
        return 0.0;
    auto record = road.s_to_speed.upper_bound(s);
    if (record == road.s_to_speed.begin())
        return 0.0;
    --record;
    const std::string& maximum = record->second.max;
    if (maximum.empty())
        return 0.0;
    char* end = nullptr;
    const double value = std::strtod(maximum.c_str(), &end);
    if (end == maximum.c_str() || end == nullptr || *end != '\0' ||
        !std::isfinite(value) || value < 0.0)
        return 0.0;
    const std::string& unit = record->second.unit;
    if (unit.empty() || unit == "m/s")
        return value * 3.6;
    if (unit == "km/h")
        return value;
    if (unit == "mph")
        return value * 1.609344;
    return 0.0;
}

void AddSplineKeys(const odr::CubicSpline& spline, const double begin, const double end,
                   std::set<double>* positions)
{
    for (const auto& s_poly : spline.s0_to_poly)
        if (s_poly.first >= begin && s_poly.first <= end)
            positions->insert(s_poly.first);
}

bool AddDensePositions(const double begin, const double end, const double spacing,
                       const std::size_t max_points, const char* kind,
                       std::set<double>* positions, std::string* error)
{
    if (!(end > begin) || !(spacing > 0.0) || !std::isfinite(spacing))
        return Fail(error, std::string("V2 ") + kind + " sampling has an invalid interval or spacing");
    const double span = end - begin;
    const double steps = std::ceil(span / spacing);
    if (!std::isfinite(steps) || steps > static_cast<double>(max_points))
        return Fail(error, std::string("V2 ") + kind + " sampling exceeds the configured point budget");
    positions->insert(begin);
    const std::size_t count = static_cast<std::size_t>(steps);
    for (std::size_t index = 1; index < count; ++index)
    {
        const double s = begin + static_cast<double>(index) * spacing;
        if (s >= end)
            break;
        positions->insert(s);
    }
    positions->insert(end);
    if (positions->size() > max_points)
        return Fail(error, std::string("V2 ") + kind + " sampling exceeds the configured point budget");
    return true;
}

bool SamplingPositions(const odr::Road& road, const odr::LaneSection& section,
                       const odr::Lane& lane, const bool dense,
                       const BuildOptions& options, const char* kind,
                       std::set<double>* positions, std::string* error)
{
    const double begin = section.s0;
    const double end = road.get_lanesection_end(section);
    if (!(end > begin) || !Finite(begin) || !Finite(end))
        return Fail(error, std::string("V2 lane section for ") + kind + " has an invalid s interval");
    positions->clear();
    positions->insert(begin);
    positions->insert(end);
    for (const auto& s_geometry : road.ref_line.s0_to_geometry)
        if (s_geometry.first >= begin && s_geometry.first <= end)
            positions->insert(s_geometry.first);
    AddSplineKeys(lane.lane_width, begin, end, positions);
    AddSplineKeys(lane.lane_border, begin, end, positions);
    AddSplineKeys(road.lane_offset, begin, end, positions);
    for (const auto& s_height : lane.s_to_height_offset)
        if (s_height.first >= begin && s_height.first <= end)
            positions->insert(s_height.first);
    const int inner_id = lane.id == 0 ? 0 : (lane.id > 0 ? lane.id - 1 : lane.id + 1);
    const auto inner = section.id_to_lane.find(inner_id);
    if (inner != section.id_to_lane.end() && lane.id != 0)
    {
        AddSplineKeys(inner->second.lane_width, begin, end, positions);
        AddSplineKeys(inner->second.outer_border, begin, end, positions);
    }
    if (dense &&
        !AddDensePositions(begin, end, options.point_spacing_m,
                           options.max_points_per_lane, kind, positions, error))
        return false;
    if (positions->size() > options.max_points_per_lane)
        return Fail(error, std::string("V2 ") + kind + " point count exceeds the configured budget");
    return true;
}

bool MakePoint(const odr::Road& road, const odr::LaneSection& section,
               const double s, const double t, PointRecord* point,
               std::string* error)
{
    if (point == nullptr)
        return Fail(error, "V2 point output is null");
    double sample_s = s;
    const double end = road.get_lanesection_end(section);
    if (end > section.s0 && sample_s >= end)
        sample_s = std::nextafter(end, section.s0);
    try
    {
        const odr::Vec3D xyz = road.get_surface_pt(sample_s, t);
        point->x = xyz[0];
        point->y = xyz[1];
        point->z = xyz[2];
        point->s = s;
        point->t = t;
    }
    catch (const std::exception& exception)
    {
        return Fail(error, std::string("V2 lane point sampling failed: ") + exception.what());
    }
    if (!PointFinite(*point))
        return Fail(error, "V2 lane point sampling produced a non-finite value");
    return true;
}

void AddRoadMarkGroup(const odr::LaneSection& section, const odr::RoadMarkGroup& group,
                      const double next_s, const double section_end, double* s0, double* s1)
{
    *s0 = section.s0 + group.s_offset;
    *s1 = next_s > *s0 ? std::min(next_s, section_end) : section_end;
}

} // namespace

StringRef MapSnapshotV2::Intern(const std::string& value)
{
    StringRef ref;
    ref.offset = string_data.size();
    ref.size = value.size();
    string_data.insert(string_data.end(), value.begin(), value.end());
    return ref;
}

void MapSnapshotV2::ClearRoute()
{
    route.clear();
    has_route = false;
    start_road_index = -1;
    goal_road_index = -1;
    start_s = 0.0;
    start_t = 0.0;
    goal_s = 0.0;
    goal_t = 0.0;
}

bool MapSnapshotV2::Build(const odr::OpenDriveMap& map,
                          const BuildOptions& options,
                          std::string* error)
{
    if (error != nullptr)
        error->clear();
    roads.clear();
    lane_sections.clear();
    lanes.clear();
    widths.clear();
    lane_points.clear();
    border_points.clear();
    road_marks.clear();
    road_mark_points.clear();
    reference_points.clear();
    logic_points.clear();
    lane_links.clear();
    routing_edges.clear();
    signals.clear();
    signal_lanes.clear();
    objects.clear();
    object_corners.clear();
    object_repeats.clear();
    string_data.clear();
    ClearRoute();

    if (!map.is_valid())
        return Fail(error, std::string("cannot build V2 snapshot from invalid OpenDRIVE: ") + map.get_parse_error());
    if (!(options.point_spacing_m > 0.0) || !Finite(options.point_spacing_m))
        return Fail(error, "V2 point spacing must be finite and positive");
    if (!(options.geometry_tolerance_m > 0.0) || !Finite(options.geometry_tolerance_m))
        return Fail(error, "V2 geometry tolerance must be finite and positive");
    if (options.max_points_per_lane == 0U)
        return Fail(error, "V2 point budget must be positive");

    std::unordered_map<std::string, std::uint32_t> road_index;
    std::unordered_map<odr::LaneKey, std::uint32_t> lane_index;

    try
    {
        for (const auto& id_road : map.id_to_road)
        {
            const odr::Road& road = id_road.second;
            const std::uint32_t road_position = static_cast<std::uint32_t>(roads.size());
            if (roads.size() >= std::numeric_limits<std::uint32_t>::max())
                return Fail(error, "V2 road count exceeds uint32_t");
            road_index.emplace(road.id, road_position);
            roads.emplace_back();
            RoadRecord& road_record = roads.back();
            road_record.id = Intern(road.id);
            road_record.name = Intern(road.name);
            road_record.junction = Intern(road.junction);
            road_record.length = road.length;
            road_record.first_section = static_cast<std::uint32_t>(lane_sections.size());

            for (const auto& s_section : road.s_to_lanesection)
            {
                const odr::LaneSection& section = s_section.second;
                const double section_end = road.get_lanesection_end(section);
                if (!(section_end > section.s0) || !Finite(section.s0) || !Finite(section_end))
                    return Fail(error, "V2 road " + road.id + " has an invalid laneSection interval");

                lane_sections.emplace_back();
                LaneSectionRecord& section_record = lane_sections.back();
                section_record.road_index = road_position;
                section_record.s0 = section.s0;
                section_record.end_s = section_end;
                section_record.first_lane = static_cast<std::uint32_t>(lanes.size());

                for (const auto& id_lane : section.id_to_lane)
                {
                    const odr::Lane& lane = id_lane.second;
                    if (lanes.size() >= std::numeric_limits<std::uint32_t>::max())
                        return Fail(error, "V2 lane count exceeds uint32_t");
                    const std::uint32_t lane_position = static_cast<std::uint32_t>(lanes.size());
                    lane_index.emplace(odr::LaneKey(road.id, section.s0, lane.id), lane_position);

                    lanes.emplace_back();
                    LaneRecord& lane_record = lanes.back();
                    lane_record.road_index = road_position;
                    lane_record.section_index = static_cast<std::uint32_t>(lane_sections.size() - 1U);
                    lane_record.id = static_cast<std::int32_t>(lane.id);
                    lane_record.speed_kmh = SpeedKmh(road, section.s0);
                    lane_record.type = Intern(lane.type);

                    if (!lane.lane_width.empty())
                    {
                        lane_record.width_source = 1;
                        lane_record.first_width = static_cast<std::uint32_t>(widths.size());
                        for (const auto& s_poly : lane.lane_width.s0_to_poly)
                        {
                            widths.push_back(WidthRecord{s_poly.first, s_poly.second.a, s_poly.second.b,
                                                         s_poly.second.c, s_poly.second.d});
                        }
                        lane_record.width_count = static_cast<std::uint32_t>(widths.size()) - lane_record.first_width;
                    }
                    else if (!lane.lane_border.empty())
                    {
                        lane_record.width_source = 2;
                        lane_record.first_width = static_cast<std::uint32_t>(widths.size());
                        for (const auto& s_poly : lane.lane_border.s0_to_poly)
                        {
                            widths.push_back(WidthRecord{s_poly.first, s_poly.second.a, s_poly.second.b,
                                                         s_poly.second.c, s_poly.second.d});
                        }
                        lane_record.width_count = static_cast<std::uint32_t>(widths.size()) - lane_record.first_width;
                    }

                    std::set<double> positions;
                    if (!SamplingPositions(road, section, lane, true, options, "lane",
                                           &positions, error))
                        return false;

                    const int inner_id = lane.id > 0 ? lane.id - 1 : lane.id + 1;
                    const auto inner = lane.id == 0
                                           ? section.id_to_lane.end()
                                           : section.id_to_lane.find(inner_id);
                    lane_record.first_center_point = static_cast<std::uint32_t>(lane_points.size());
                    lane_record.first_border_point = static_cast<std::uint32_t>(border_points.size());
                    for (const double s : positions)
                    {
                        const double outer = lane.outer_border.get(s);
                        const double inner_t = inner == section.id_to_lane.end()
                                                   ? outer
                                                   : inner->second.outer_border.get(s);
                        const double center_t = 0.5 * (outer + inner_t);
                        PointRecord center;
                        if (!MakePoint(road, section, s, center_t, &center, error))
                            return false;
                        lane_points.push_back(center);
                        PointRecord border;
                        const double border_t = outer == inner_t ? outer : std::nextafter(outer, inner_t);
                        if (!MakePoint(road, section, s, border_t, &border, error))
                            return false;
                        border.t = outer;
                        border_points.push_back(border);
                    }
                    lane_record.center_point_count =
                        static_cast<std::uint32_t>(lane_points.size()) - lane_record.first_center_point;
                    lane_record.border_point_count =
                        static_cast<std::uint32_t>(border_points.size()) - lane_record.first_border_point;

                    std::set<double> logical_positions;
                    if (!SamplingPositions(road, section, lane, false, options, "logic",
                                           &logical_positions, error))
                        return false;
                    lane_record.first_logic_point = static_cast<std::uint32_t>(logic_points.size());
                    for (const double s : logical_positions)
                    {
                        const double outer = lane.outer_border.get(s);
                        const double inner_t = inner == section.id_to_lane.end()
                                                   ? outer
                                                   : inner->second.outer_border.get(s);
                        const double border_t = outer == inner_t ? outer : std::nextafter(outer, inner_t);
                        PointRecord point;
                        if (!MakePoint(road, section, s, border_t, &point, error))
                            return false;
                        point.t = outer;
                        logic_points.push_back(point);
                    }
                    lane_record.logic_point_count =
                        static_cast<std::uint32_t>(logic_points.size()) - lane_record.first_logic_point;

                    lane_record.first_road_mark = static_cast<std::uint32_t>(road_marks.size());
                    std::vector<const odr::RoadMarkGroup*> groups;
                    for (const odr::RoadMarkGroup& group : lane.roadmark_groups)
                        groups.push_back(&group);
                    for (std::size_t group_index = 0; group_index < groups.size(); ++group_index)
                    {
                        const odr::RoadMarkGroup& group = *groups[group_index];
                        const double next_group_s =
                            group_index + 1U < groups.size()
                                ? section.s0 + groups[group_index + 1U]->s_offset
                                : section_end;
                        double mark_s0 = 0.0;
                        double mark_s1 = 0.0;
                        AddRoadMarkGroup(section, group, next_group_s, section_end,
                                         &mark_s0, &mark_s1);
                        if (!(mark_s1 > mark_s0))
                            continue;
                        road_marks.emplace_back();
                        RoadMarkRecord& mark = road_marks.back();
                        mark.lane_index = lane_position;
                        mark.s0 = mark_s0;
                        mark.s1 = mark_s1;
                        mark.width = group.width;
                        mark.height = group.height;
                        mark.type = Intern(group.type);
                        mark.color = Intern(group.color);
                        mark.material = Intern(group.material);
                        mark.weight = Intern(group.weight);
                        mark.lane_change = Intern(group.lane_change);
                        mark.first_point = static_cast<std::uint32_t>(road_mark_points.size());
                        std::set<double> mark_positions;
                        if (!AddDensePositions(mark_s0, mark_s1, options.point_spacing_m,
                                               options.max_points_per_lane, "road-mark",
                                               &mark_positions, error))
                            return false;
                        for (const double s : mark_positions)
                        {
                            const double outer = lane.outer_border.get(s);
                            const double inner_t = inner == section.id_to_lane.end()
                                                       ? outer
                                                       : inner->second.outer_border.get(s);
                            const double border_t = outer == inner_t ? outer : std::nextafter(outer, inner_t);
                            PointRecord point;
                            if (!MakePoint(road, section, s, border_t, &point, error))
                                return false;
                            point.t = outer;
                            road_mark_points.push_back(point);
                        }
                        mark.point_count =
                            static_cast<std::uint32_t>(road_mark_points.size()) - mark.first_point;
                    }
                    lane_record.road_mark_count =
                        static_cast<std::uint32_t>(road_marks.size()) - lane_record.first_road_mark;
                }
                section_record.lane_count =
                    static_cast<std::uint32_t>(lanes.size()) - section_record.first_lane;
            }
            road_record.section_count =
                static_cast<std::uint32_t>(lane_sections.size()) - road_record.first_section;
            road_record.first_reference_point = static_cast<std::uint32_t>(reference_points.size());

            std::set<double> reference_positions;
            AddDensePositions(0.0, road.length, options.point_spacing_m,
                              options.max_points_per_lane, "reference-line",
                              &reference_positions, error);
            for (const auto& s_geometry : road.ref_line.s0_to_geometry)
                reference_positions.insert(s_geometry.first);
            for (const auto& s_elevation : road.ref_line.elevation_profile.s0_to_poly)
                if (s_elevation.first >= 0.0 && s_elevation.first <= road.length)
                    reference_positions.insert(s_elevation.first);
            for (const double s : reference_positions)
            {
                const odr::Vec3D xyz = road.ref_line.get_xyz(s);
                const odr::Vec3D gradient = road.ref_line.get_grad(s);
                ReferencePointRecord point;
                point.x = xyz[0];
                point.y = xyz[1];
                point.z = xyz[2];
                point.s = s;
                point.yaw = std::atan2(gradient[1], gradient[0]);
                reference_points.push_back(point);
            }
            road_record.reference_point_count =
                static_cast<std::uint32_t>(reference_points.size()) - road_record.first_reference_point;
        }

        const odr::LaneTopology topology = odr::BuildLaneTopology(map.id_to_road, map.id_to_junction);
        const auto append_links = [&](const odr::LaneConnections& connections, const bool source_at_begin,
                                      std::vector<LinkRecord>* output) -> bool {
            for (const auto& source : connections)
            {
                const auto source_lane = lane_index.find(source.first);
                if (source_lane == lane_index.end())
                    return Fail(error, "V2 topology references a missing source lane");
                for (const odr::LaneConnectionTarget& target : source.second)
                {
                    const auto target_lane = lane_index.find(target.lane);
                    if (target_lane == lane_index.end())
                        return Fail(error, "V2 topology references a missing target lane");
                    const auto road = map.id_to_road.find(source.first.road_id);
                    double weight = 0.0;
                    if (road != map.id_to_road.end())
                    {
                        const auto section = road->second.s_to_lanesection.find(source.first.lanesection_s0);
                        if (section != road->second.s_to_lanesection.end())
                            weight = road->second.get_lanesection_length(section->second);
                    }
                    LinkRecord link;
                    link.from_lane = source_lane->second;
                    link.to_lane = target_lane->second;
                    link.weight = weight;
                    link.from_at_begin = source_at_begin ? 1U : 0U;
                    link.to_at_begin = target.at_begin ? 1U : 0U;
                    link.directed = 0U;
                    output->push_back(link);
                }
            }
            return true;
        };
        if (!append_links(topology.begin_connections, true, &lane_links) ||
            !append_links(topology.end_connections, false, &lane_links))
            return false;

        const odr::RoutingGraph graph = map.get_routing_graph();
        for (const odr::RoutingGraphEdge& edge : graph.edges)
        {
            const auto from = lane_index.find(edge.from);
            const auto to = lane_index.find(edge.to);
            if (from == lane_index.end() || to == lane_index.end())
                return Fail(error, "V2 routing graph references a lane absent from the snapshot");
            LinkRecord link;
            link.from_lane = from->second;
            link.to_lane = to->second;
            link.weight = edge.weight;
            link.directed = 1U;
            routing_edges.push_back(link);
        }
        std::sort(routing_edges.begin(), routing_edges.end(),
                  [](const LinkRecord& lhs, const LinkRecord& rhs) {
                      if (lhs.from_lane != rhs.from_lane)
                          return lhs.from_lane < rhs.from_lane;
                      if (lhs.to_lane != rhs.to_lane)
                          return lhs.to_lane < rhs.to_lane;
                      return lhs.weight < rhs.weight;
                  });

        for (const auto& id_road : map.id_to_road)
        {
            const odr::Road& road = id_road.second;
            const std::uint32_t road_position = road_index.at(road.id);
            for (const auto& id_signal : road.id_to_signal)
            {
                const odr::RoadSignal& signal = id_signal.second;
                signals.emplace_back();
                SignalRecord& record = signals.back();
                record.road_index = road_position;
                record.id = Intern(signal.id);
                record.name = Intern(signal.name);
                record.country = Intern(signal.country);
                record.type = Intern(signal.type);
                record.subtype = Intern(signal.subtype);
                record.unit = Intern(signal.unit);
                record.text = Intern(signal.text);
                record.orientation = Intern(signal.orientation);
                record.s0 = signal.s0;
                record.t0 = signal.t0;
                record.z_offset = signal.zOffset;
                record.value = signal.value;
                record.height = signal.height;
                record.width = signal.width;
                record.h_offset = signal.hOffset;
                record.pitch = signal.pitch;
                record.roll = signal.roll;
                record.is_dynamic = signal.is_dynamic ? 1U : 0U;
                record.first_lane_ref = static_cast<std::uint32_t>(signal_lanes.size());
                for (const auto& s_section : road.s_to_lanesection)
                    for (const auto& id_lane : s_section.second.id_to_lane)
                        for (const odr::LaneValidityRecord& validity : signal.lane_validities)
                            if (id_lane.first >= validity.from_lane &&
                                id_lane.first <= validity.to_lane)
                            {
                                const auto lane = lane_index.find(
                                    odr::LaneKey(road.id, s_section.first, id_lane.first));
                                if (lane != lane_index.end())
                                    signal_lanes.push_back(LaneRefRecord{lane->second});
                                break;
                            }
                record.lane_ref_count =
                    static_cast<std::uint32_t>(signal_lanes.size()) - record.first_lane_ref;
            }

            for (const auto& id_object : road.id_to_object)
            {
                const odr::RoadObject& object = id_object.second;
                objects.emplace_back();
                ObjectRecord& record = objects.back();
                record.road_index = road_position;
                record.id = Intern(object.id);
                record.type = Intern(object.type);
                record.name = Intern(object.name);
                record.orientation = Intern(object.orientation);
                record.subtype = Intern(object.subtype);
                record.s0 = object.s0;
                record.t0 = object.t0;
                record.z0 = object.z0;
                record.length = object.length;
                record.valid_length = object.valid_length;
                record.width = object.width;
                record.radius = object.radius;
                record.height = object.height;
                record.hdg = object.hdg;
                record.pitch = object.pitch;
                record.roll = object.roll;
                record.is_dynamic = object.is_dynamic ? 1U : 0U;
                record.first_outline = static_cast<std::uint32_t>(object_corners.size());
                for (const odr::RoadObjectOutline& outline : object.outlines)
                    for (const odr::RoadObjectCorner& corner : outline.outline)
                        object_corners.push_back(ObjectCornerRecord{
                            corner.pt[0], corner.pt[1], corner.pt[2], corner.height,
                            static_cast<std::int32_t>(corner.id),
                            static_cast<std::int32_t>(corner.type)});
                record.outline_count =
                    static_cast<std::uint32_t>(object_corners.size()) - record.first_outline;
                record.first_repeat = static_cast<std::uint32_t>(object_repeats.size());
                for (const odr::RoadObjectRepeat& repeat : object.repeats)
                    object_repeats.push_back(ObjectRepeatRecord{
                        repeat.s0, repeat.length, repeat.distance, repeat.t_start,
                        repeat.t_end, repeat.width_start, repeat.width_end,
                        repeat.height_start, repeat.height_end, repeat.z_offset_start,
                        repeat.z_offset_end});
                record.repeat_count =
                    static_cast<std::uint32_t>(object_repeats.size()) - record.first_repeat;
                record.first_lane_ref = static_cast<std::uint32_t>(signal_lanes.size());
                for (const auto& s_section : road.s_to_lanesection)
                    for (const auto& id_lane : s_section.second.id_to_lane)
                        for (const odr::LaneValidityRecord& validity : object.lane_validities)
                            if (id_lane.first >= validity.from_lane &&
                                id_lane.first <= validity.to_lane)
                            {
                                const auto lane = lane_index.find(
                                    odr::LaneKey(road.id, s_section.first, id_lane.first));
                                if (lane != lane_index.end())
                                    signal_lanes.push_back(LaneRefRecord{lane->second});
                                break;
                            }
                record.lane_ref_count =
                    static_cast<std::uint32_t>(signal_lanes.size()) - record.first_lane_ref;
            }
        }
    }
    catch (const std::exception& exception)
    {
        return Fail(error, std::string("V2 snapshot build failed: ") + exception.what());
    }

    return Validate(error);
}

bool MapSnapshotV2::SetRoute(const std::vector<RouteInput>& route_input,
                             const std::string& start_road_id,
                             const double start_s_value,
                             const double start_t_value,
                             const std::string& goal_road_id,
                             const double goal_s_value,
                             const double goal_t_value,
                             std::string* error)
{
    ClearRoute();
    if (route_input.empty())
        return Fail(error, "V2 route must not be empty");
    if (!Finite(start_s_value) || !Finite(start_t_value) ||
        !Finite(goal_s_value) || !Finite(goal_t_value))
        return Fail(error, "V2 route ST values must be finite");

    std::map<std::string, std::uint32_t> indices;
    for (std::uint32_t index = 0; index < roads.size(); ++index)
    {
        std::string id;
        if (!RefString(string_data, roads[index].id, &id))
            return Fail(error, "V2 road id string is invalid");
        indices.emplace(id, index);
    }
    const auto start = indices.find(start_road_id);
    const auto goal = indices.find(goal_road_id);
    if (start == indices.end() || goal == indices.end())
        return Fail(error, "V2 route endpoints do not name roads in this snapshot");
    if (start_s_value < 0.0 || start_s_value > roads[start->second].length ||
        goal_s_value < 0.0 || goal_s_value > roads[goal->second].length)
        return Fail(error, "V2 route endpoint s lies outside its road");

    for (const RouteInput& input : route_input)
    {
        const auto road = indices.find(input.road_id);
        if (road == indices.end())
            return Fail(error, "V2 route references a road absent from this snapshot");
        RouteRecord record;
        record.road_index = road->second;
        record.increasing_s = input.increasing_s ? 1U : 0U;
        route.push_back(record);
    }
    has_route = true;
    start_road_index = static_cast<std::int32_t>(start->second);
    goal_road_index = static_cast<std::int32_t>(goal->second);
    start_s = start_s_value;
    start_t = start_t_value;
    goal_s = goal_s_value;
    goal_t = goal_t_value;
    return true;
}

bool MapSnapshotV2::Validate(std::string* error) const
{
    if (error != nullptr)
        error->clear();
    if (roads.empty())
        return Fail(error, "V2 snapshot must contain at least one road");
    if (roads.size() > std::numeric_limits<std::uint32_t>::max() ||
        lane_sections.size() > std::numeric_limits<std::uint32_t>::max() ||
        lanes.size() > std::numeric_limits<std::uint32_t>::max())
        return Fail(error, "V2 snapshot record count exceeds uint32_t");

    const auto validate_ref = [&](const StringRef& ref, const char* field) -> bool {
        if (!RefValid(ref, string_data.size()))
            return Fail(error, std::string("V2 ") + field + " string reference is out of bounds");
        return true;
    };
    for (std::uint32_t road_idx = 0; road_idx < roads.size(); ++road_idx)
    {
        const RoadRecord& road = roads[road_idx];
        if (!validate_ref(road.id, "road id") ||
            !validate_ref(road.name, "road name") ||
            !validate_ref(road.junction, "road junction"))
            return false;
        if (!Finite(road.length) || road.length <= 0.0)
            return Fail(error, "V2 road length must be finite and positive");
        if (!RangeFits(road.first_section, road.section_count, lane_sections.size(), "road section", error) ||
            !RangeFits(road.first_reference_point, road.reference_point_count, reference_points.size(),
                       "road reference point", error))
            return false;
        double previous_end_s = 0.0;
        for (std::uint32_t offset = 0; offset < road.section_count; ++offset)
        {
            const std::uint32_t section_index = road.first_section + offset;
            const LaneSectionRecord& section = lane_sections[section_index];
            if (section.road_index != road_idx)
                return Fail(error, "V2 road section owner index is inconsistent");
            if (offset > 0U && section.s0 < previous_end_s)
                return Fail(error, "V2 road section s intervals overlap or are unordered");
            previous_end_s = section.end_s;
        }
    }
    for (std::uint32_t section_index = 0; section_index < lane_sections.size(); ++section_index)
    {
        const LaneSectionRecord& section = lane_sections[section_index];
        if (section.road_index >= roads.size())
            return Fail(error, "V2 lane section road index is out of bounds");
        const double road_length = roads[section.road_index].length;
        if (!Finite(section.s0) || !Finite(section.end_s) ||
            section.s0 < 0.0 || section.end_s <= section.s0 || section.end_s > road_length)
            return Fail(error, "V2 lane section s interval is invalid");
        if (!RangeFits(section.first_lane, section.lane_count, lanes.size(), "lane section lane", error))
            return false;
        for (std::uint32_t offset = 0; offset < section.lane_count; ++offset)
        {
            if (lanes[section.first_lane + offset].section_index != section_index)
                return Fail(error, "V2 lane section owner index is inconsistent");
        }
    }
    for (std::uint32_t index = 0; index < lanes.size(); ++index)
    {
        const LaneRecord& lane = lanes[index];
        if (lane.section_index >= lane_sections.size() ||
            lane.road_index >= roads.size())
            return Fail(error, "V2 lane refers to an invalid road or lane section");
        const LaneSectionRecord& section = lane_sections[lane.section_index];
        if (section.road_index != lane.road_index)
            return Fail(error, "V2 lane road index disagrees with its lane section");
        if (!Finite(lane.speed_kmh) || lane.speed_kmh < 0.0)
            return Fail(error, "V2 lane speed must be finite and non-negative");
        if (lane.width_source > 2U)
            return Fail(error, "V2 lane width source is invalid");
        if (lane.id == 0 && lane.width_source != 0U)
            return Fail(error, "V2 center lane must not carry a width source");
        if ((lane.width_source == 0U && lane.width_count != 0U) ||
            (lane.width_source != 0U && lane.width_count == 0U))
            return Fail(error, "V2 lane width source disagrees with width polynomial count");
        if (!validate_ref(lane.type, "lane type"))
            return false;
        if (!RangeFits(lane.first_width, lane.width_count, widths.size(), "lane width", error) ||
            !RangeFits(lane.first_center_point, lane.center_point_count, lane_points.size(),
                       "lane center point", error) ||
            !RangeFits(lane.first_border_point, lane.border_point_count, border_points.size(),
                       "lane border point", error) ||
            !RangeFits(lane.first_road_mark, lane.road_mark_count, road_marks.size(), "lane road mark", error) ||
            !RangeFits(lane.first_logic_point, lane.logic_point_count, logic_points.size(),
                       "lane logic point", error))
            return false;
        for (std::uint32_t offset = 0; offset < lane.road_mark_count; ++offset)
        {
            if (road_marks[lane.first_road_mark + offset].lane_index != index)
                return Fail(error, "V2 road mark owner lane index is inconsistent");
        }
    }
    for (const WidthRecord& width : widths)
        if (!Finite(width.s0) || !Finite(width.a) || !Finite(width.b) ||
            !Finite(width.c) || !Finite(width.d))
            return Fail(error, "V2 width polynomial contains a non-finite value");
    for (const PointRecord& point : lane_points)
        if (!PointFinite(point))
            return Fail(error, "V2 lane point contains a non-finite value");
    for (const PointRecord& point : border_points)
        if (!PointFinite(point))
            return Fail(error, "V2 border point contains a non-finite value");
    for (const PointRecord& point : road_mark_points)
        if (!PointFinite(point))
            return Fail(error, "V2 road mark point contains a non-finite value");
    for (const PointRecord& point : logic_points)
        if (!PointFinite(point))
            return Fail(error, "V2 logic point contains a non-finite value");
    for (const PointRecord& point : lane_points)
        if (point.s < 0.0)
            return Fail(error, "V2 lane point has a negative s");
    for (const ReferencePointRecord& point : reference_points)
        if (!Finite(point.x) || !Finite(point.y) || !Finite(point.z) ||
            !Finite(point.s) || !Finite(point.yaw))
            return Fail(error, "V2 reference point contains a non-finite value");
    for (const RoadMarkRecord& mark : road_marks)
    {
        if (mark.lane_index >= lanes.size())
            return Fail(error, "V2 road mark lane index is out of bounds");
        if (!Finite(mark.s0) || !Finite(mark.s1) || !Finite(mark.width) ||
            !Finite(mark.height) || mark.s1 <= mark.s0)
            return Fail(error, "V2 road mark interval or dimensions are invalid");
        if (!validate_ref(mark.type, "road mark type") ||
            !validate_ref(mark.color, "road mark color") ||
            !validate_ref(mark.material, "road mark material") ||
            !validate_ref(mark.weight, "road mark weight") ||
            !validate_ref(mark.lane_change, "road mark lane change") ||
            !RangeFits(mark.first_point, mark.point_count, road_mark_points.size(),
                       "road mark point", error))
            return false;
    }
    for (const LinkRecord& link : lane_links)
        if (link.from_lane >= lanes.size() || link.to_lane >= lanes.size() ||
            !Finite(link.weight) || link.weight < 0.0 ||
            link.from_at_begin > 1U || link.to_at_begin > 1U || link.directed > 1U)
            return Fail(error, "V2 lane link is invalid");
    for (const LinkRecord& link : routing_edges)
        if (link.from_lane >= lanes.size() || link.to_lane >= lanes.size() ||
            !Finite(link.weight) || link.weight < 0.0 ||
            link.from_at_begin > 1U || link.to_at_begin > 1U || link.directed != 1U)
            return Fail(error, "V2 routing edge is invalid");
    for (const SignalRecord& signal : signals)
    {
        if (signal.road_index >= roads.size() || signal.is_dynamic > 1U)
            return Fail(error, "V2 signal road index or dynamic flag is invalid");
        if (!Finite(signal.s0) || !Finite(signal.t0) || !Finite(signal.z_offset) ||
            !Finite(signal.value) || !Finite(signal.height) || !Finite(signal.width) ||
            !Finite(signal.h_offset) || !Finite(signal.pitch) || !Finite(signal.roll))
            return Fail(error, "V2 signal contains a non-finite value");
        if (!validate_ref(signal.id, "signal id") ||
            !validate_ref(signal.name, "signal name") ||
            !validate_ref(signal.country, "signal country") ||
            !validate_ref(signal.type, "signal type") ||
            !validate_ref(signal.subtype, "signal subtype") ||
            !validate_ref(signal.unit, "signal unit") ||
            !validate_ref(signal.text, "signal text") ||
            !validate_ref(signal.orientation, "signal orientation") ||
            !RangeFits(signal.first_lane_ref, signal.lane_ref_count, signal_lanes.size(),
                       "signal lane", error))
            return false;
    }
    for (const ObjectRecord& object : objects)
    {
        if (object.road_index >= roads.size() || object.is_dynamic > 1U)
            return Fail(error, "V2 object road index or dynamic flag is invalid");
        if (!Finite(object.s0) || !Finite(object.t0) || !Finite(object.z0) ||
            !Finite(object.length) || !Finite(object.valid_length) ||
            !Finite(object.width) || !Finite(object.radius) ||
            !Finite(object.height) || !Finite(object.hdg) ||
            !Finite(object.pitch) || !Finite(object.roll))
            return Fail(error, "V2 object contains a non-finite value");
        if (!validate_ref(object.id, "object id") ||
            !validate_ref(object.type, "object type") ||
            !validate_ref(object.name, "object name") ||
            !validate_ref(object.orientation, "object orientation") ||
            !validate_ref(object.subtype, "object subtype") ||
            !RangeFits(object.first_outline, object.outline_count, object_corners.size(),
                       "object outline", error) ||
            !RangeFits(object.first_repeat, object.repeat_count, object_repeats.size(),
                       "object repeat", error) ||
            !RangeFits(object.first_lane_ref, object.lane_ref_count, signal_lanes.size(),
                       "object lane", error))
            return false;
    }
    for (const ObjectCornerRecord& corner : object_corners)
        if (!Finite(corner.x) || !Finite(corner.y) || !Finite(corner.z) ||
            !Finite(corner.height))
            return Fail(error, "V2 object corner contains a non-finite value");
    for (const ObjectRepeatRecord& repeat : object_repeats)
        if (!Finite(repeat.s0) || !Finite(repeat.length) || !Finite(repeat.distance) ||
            !Finite(repeat.t_start) || !Finite(repeat.t_end) ||
            !Finite(repeat.width_start) || !Finite(repeat.width_end) ||
            !Finite(repeat.height_start) || !Finite(repeat.height_end) ||
            !Finite(repeat.z_offset_start) || !Finite(repeat.z_offset_end))
            return Fail(error, "V2 object repeat contains a non-finite value");
    for (const LaneRefRecord& lane : signal_lanes)
        if (lane.lane_index >= lanes.size())
            return Fail(error, "V2 signal/object lane reference is out of bounds");
    if (!Finite(start_s) || !Finite(start_t) || !Finite(goal_s) || !Finite(goal_t))
        return Fail(error, "V2 route ST contains a non-finite value");
    if (has_route)
    {
        if (route.empty() ||
            start_road_index < 0 || goal_road_index < 0 ||
            static_cast<std::uint32_t>(start_road_index) >= roads.size() ||
            static_cast<std::uint32_t>(goal_road_index) >= roads.size())
            return Fail(error, "V2 route metadata is incomplete or out of bounds");
        for (const RouteRecord& record : route)
            if (record.road_index >= roads.size() || record.increasing_s > 1U)
                return Fail(error, "V2 route record is invalid");
    }
    else if (!route.empty())
        return Fail(error, "V2 route records exist without route metadata");
    return true;
}

std::vector<std::uint8_t> MapSnapshotV2::Serialize(std::string* error) const
{
    if (error != nullptr)
        error->clear();
    if (!Validate(error))
        return {};
    if (sizeof(std::uint32_t) != 4U || sizeof(std::uint64_t) != 8U)
    {
        Fail(error, "V2 serialization requires 32/64-bit integer widths");
        return {};
    }
    const std::uint16_t endian_probe = 1U;
    if (*reinterpret_cast<const std::uint8_t*>(&endian_probe) != 1U)
    {
        Fail(error, "V2 serialization requires a little-endian host");
        return {};
    }

    std::array<SectionEntry, kSectionCount> entries{};
    std::size_t offset = sizeof(SnapshotHeader) + sizeof(SectionEntry) * kSectionCount;
    const auto configure = [&](const SectionId id, const std::uint64_t record_size,
                               const std::uint64_t count, const std::size_t bytes) -> bool {
        SectionEntry& entry = entries[SectionIndex(id)];
        entry.id = static_cast<std::uint32_t>(id);
        entry.record_size = record_size;
        entry.count = count;
        entry.offset = offset;
        entry.bytes = bytes;
        if (!CheckedAdd(offset, bytes, &offset))
            return Fail(error, "V2 payload size overflows size_t");
        return true;
    };
    const auto vector_bytes = [&](const auto& records, const char* name, std::size_t* bytes) -> bool {
        if (!CheckedMultiply(records.size(), sizeof(typename std::decay<decltype(records)>::type::value_type), bytes))
            return Fail(error, std::string("V2 ") + name + " byte size overflows size_t");
        return true;
    };
    std::size_t bytes = 0;
    if (!vector_bytes(string_data, "string", &bytes) ||
        !configure(SectionId::Strings, 1U, static_cast<std::uint64_t>(string_data.size()), bytes) ||
        !vector_bytes(roads, "road", &bytes) ||
        !configure(SectionId::Roads, sizeof(RoadRecord), static_cast<std::uint64_t>(roads.size()), bytes) ||
        !vector_bytes(lane_sections, "lane section", &bytes) ||
        !configure(SectionId::LaneSections, sizeof(LaneSectionRecord),
                   static_cast<std::uint64_t>(lane_sections.size()), bytes) ||
        !vector_bytes(lanes, "lane", &bytes) ||
        !configure(SectionId::Lanes, sizeof(LaneRecord), static_cast<std::uint64_t>(lanes.size()), bytes) ||
        !vector_bytes(widths, "width", &bytes) ||
        !configure(SectionId::Widths, sizeof(WidthRecord), static_cast<std::uint64_t>(widths.size()), bytes) ||
        !vector_bytes(lane_points, "lane point", &bytes) ||
        !configure(SectionId::LanePoints, sizeof(PointRecord), static_cast<std::uint64_t>(lane_points.size()), bytes) ||
        !vector_bytes(border_points, "border point", &bytes) ||
        !configure(SectionId::BorderPoints, sizeof(PointRecord),
                   static_cast<std::uint64_t>(border_points.size()), bytes) ||
        !vector_bytes(road_marks, "road mark", &bytes) ||
        !configure(SectionId::RoadMarks, sizeof(RoadMarkRecord),
                   static_cast<std::uint64_t>(road_marks.size()), bytes) ||
        !vector_bytes(road_mark_points, "road mark point", &bytes) ||
        !configure(SectionId::RoadMarkPoints, sizeof(PointRecord),
                   static_cast<std::uint64_t>(road_mark_points.size()), bytes) ||
        !vector_bytes(reference_points, "reference point", &bytes) ||
        !configure(SectionId::ReferencePoints, sizeof(ReferencePointRecord),
                   static_cast<std::uint64_t>(reference_points.size()), bytes) ||
        !vector_bytes(logic_points, "logic point", &bytes) ||
        !configure(SectionId::LogicPoints, sizeof(PointRecord),
                   static_cast<std::uint64_t>(logic_points.size()), bytes) ||
        !vector_bytes(lane_links, "lane link", &bytes) ||
        !configure(SectionId::LaneLinks, sizeof(LinkRecord), static_cast<std::uint64_t>(lane_links.size()), bytes) ||
        !vector_bytes(routing_edges, "routing edge", &bytes) ||
        !configure(SectionId::RoutingEdges, sizeof(LinkRecord),
                   static_cast<std::uint64_t>(routing_edges.size()), bytes) ||
        !vector_bytes(signals, "signal", &bytes) ||
        !configure(SectionId::Signals, sizeof(SignalRecord), static_cast<std::uint64_t>(signals.size()), bytes) ||
        !vector_bytes(signal_lanes, "signal lane", &bytes) ||
        !configure(SectionId::SignalLanes, sizeof(LaneRefRecord),
                   static_cast<std::uint64_t>(signal_lanes.size()), bytes) ||
        !vector_bytes(objects, "object", &bytes) ||
        !configure(SectionId::Objects, sizeof(ObjectRecord), static_cast<std::uint64_t>(objects.size()), bytes) ||
        !vector_bytes(object_corners, "object corner", &bytes) ||
        !configure(SectionId::ObjectCorners, sizeof(ObjectCornerRecord),
                   static_cast<std::uint64_t>(object_corners.size()), bytes) ||
        !vector_bytes(object_repeats, "object repeat", &bytes) ||
        !configure(SectionId::ObjectRepeats, sizeof(ObjectRepeatRecord),
                   static_cast<std::uint64_t>(object_repeats.size()), bytes) ||
        !vector_bytes(route, "route", &bytes) ||
        !configure(SectionId::Route, sizeof(RouteRecord), static_cast<std::uint64_t>(route.size()), bytes))
        return {};

    std::vector<std::uint8_t> output;
    try
    {
        output.resize(offset);
    }
    catch (const std::exception& exception)
    {
        Fail(error, std::string("cannot allocate V2 payload: ") + exception.what());
        return {};
    }

    SnapshotHeader header;
    std::memcpy(header.magic, kSnapshotMagic, sizeof(kSnapshotMagic));
    header.version = kSnapshotVersion;
    header.header_size = sizeof(SnapshotHeader);
    header.total_size = offset;
    header.section_count = static_cast<std::uint32_t>(kSectionCount);
    header.flags = has_route ? kSnapshotFlagRoute : 0U;
    header.start_road_index = start_road_index;
    header.goal_road_index = goal_road_index;
    header.start_s = start_s;
    header.start_t = start_t;
    header.goal_s = goal_s;
    header.goal_t = goal_t;
    header.road_count = static_cast<std::uint32_t>(roads.size());
    header.route_count = static_cast<std::uint32_t>(route.size());
    std::memcpy(output.data(), &header, sizeof(header));
    std::memcpy(output.data() + sizeof(header), entries.data(), sizeof(SectionEntry) * kSectionCount);

    const auto copy_records = [&](const SectionId id, const auto& records) {
        if (!records.empty())
            std::memcpy(output.data() + entries[SectionIndex(id)].offset, records.data(),
                        entries[SectionIndex(id)].bytes);
    };
    if (!string_data.empty())
        std::memcpy(output.data() + entries[SectionIndex(SectionId::Strings)].offset,
                    string_data.data(), string_data.size());
    copy_records(SectionId::Roads, roads);
    copy_records(SectionId::LaneSections, lane_sections);
    copy_records(SectionId::Lanes, lanes);
    copy_records(SectionId::Widths, widths);
    copy_records(SectionId::LanePoints, lane_points);
    copy_records(SectionId::BorderPoints, border_points);
    copy_records(SectionId::RoadMarks, road_marks);
    copy_records(SectionId::RoadMarkPoints, road_mark_points);
    copy_records(SectionId::ReferencePoints, reference_points);
    copy_records(SectionId::LogicPoints, logic_points);
    copy_records(SectionId::LaneLinks, lane_links);
    copy_records(SectionId::RoutingEdges, routing_edges);
    copy_records(SectionId::Signals, signals);
    copy_records(SectionId::SignalLanes, signal_lanes);
    copy_records(SectionId::Objects, objects);
    copy_records(SectionId::ObjectCorners, object_corners);
    copy_records(SectionId::ObjectRepeats, object_repeats);
    copy_records(SectionId::Route, route);
    return output;
}

bool MapSnapshotV2::Deserialize(const std::uint8_t* data, const std::size_t size,
                                MapSnapshotV2* snapshot, std::string* error)
{
    if (error != nullptr)
        error->clear();
    if (snapshot == nullptr)
        return Fail(error, "V2 deserialize output is null");
    *snapshot = MapSnapshotV2{};
    if (sizeof(std::uint32_t) != 4U || sizeof(std::uint64_t) != 8U)
        return Fail(error, "V2 deserialization requires 32/64-bit integer widths");
    const std::uint16_t endian_probe = 1U;
    if (*reinterpret_cast<const std::uint8_t*>(&endian_probe) != 1U)
        return Fail(error, "V2 deserialization requires a little-endian host");
    if (data == nullptr || size < sizeof(SnapshotHeader))
        return Fail(error, "V2 payload is too small for its header");
    SnapshotHeader header;
    std::memcpy(&header, data, sizeof(header));
    if (std::memcmp(header.magic, kSnapshotMagic, sizeof(kSnapshotMagic)) != 0)
        return Fail(error, "V2 payload magic is invalid");
    if (header.version != kSnapshotVersion || header.header_size != sizeof(SnapshotHeader) ||
        header.section_count != kSectionCount || header.total_size != size ||
        (header.flags & ~kSnapshotFlagRoute) != 0U)
        return Fail(error, "V2 payload header/version/size/flags is inconsistent");
    const std::size_t table_bytes = sizeof(SectionEntry) * kSectionCount;
    if (sizeof(SnapshotHeader) > size || table_bytes > size - sizeof(SnapshotHeader))
        return Fail(error, "V2 section table lies outside the payload");
    std::array<SectionEntry, kSectionCount> entries{};
    std::memcpy(entries.data(), data + sizeof(SnapshotHeader), table_bytes);
    std::size_t expected_offset = sizeof(SnapshotHeader) + table_bytes;
    for (std::size_t index = 0; index < kSectionCount; ++index)
    {
        const SectionEntry& entry = entries[index];
        if (entry.id != index + 1U || entry.offset != expected_offset ||
            entry.bytes > size - expected_offset)
            return Fail(error, "V2 section table is not ordered or lies outside the payload");
        expected_offset += static_cast<std::size_t>(entry.bytes);
    }
    if (expected_offset != size)
        return Fail(error, "V2 section bytes do not end at the payload size");

    const auto load_section = [&](const SectionId id, const std::size_t record_size,
                                  auto* output, const char* name) -> bool {
        const SectionEntry& entry = entries[SectionIndex(id)];
        if (entry.record_size != record_size)
            return Fail(error, std::string("V2 ") + name + " record size is incompatible");
        if (entry.count > std::numeric_limits<std::size_t>::max() / record_size)
            return Fail(error, std::string("V2 ") + name + " record count overflows size_t");
        std::size_t expected_bytes = 0;
        if (!CheckedMultiply(static_cast<std::size_t>(entry.count), record_size, &expected_bytes) ||
            expected_bytes != entry.bytes)
            return Fail(error, std::string("V2 ") + name + " byte size is inconsistent");
        try
        {
            output->resize(static_cast<std::size_t>(entry.count));
        }
        catch (const std::exception& exception)
        {
            return Fail(error, std::string("cannot allocate V2 ") + name + ": " + exception.what());
        }
        if (entry.bytes != 0U)
            std::memcpy(output->data(), data + entry.offset, static_cast<std::size_t>(entry.bytes));
        return true;
    };
    std::size_t string_bytes = 0;
    const SectionEntry& strings_entry = entries[SectionIndex(SectionId::Strings)];
    if (strings_entry.record_size != 1U ||
        strings_entry.count != strings_entry.bytes ||
        strings_entry.bytes > std::numeric_limits<std::size_t>::max())
        return Fail(error, "V2 string section is invalid");
    string_bytes = static_cast<std::size_t>(strings_entry.bytes);
    try
    {
        snapshot->string_data.assign(data + strings_entry.offset,
                                     data + strings_entry.offset + string_bytes);
    }
    catch (const std::exception& exception)
    {
        return Fail(error, std::string("cannot allocate V2 strings: ") + exception.what());
    }
    if (!load_section(SectionId::Roads, sizeof(RoadRecord), &snapshot->roads, "road") ||
        !load_section(SectionId::LaneSections, sizeof(LaneSectionRecord),
                      &snapshot->lane_sections, "lane section") ||
        !load_section(SectionId::Lanes, sizeof(LaneRecord), &snapshot->lanes, "lane") ||
        !load_section(SectionId::Widths, sizeof(WidthRecord), &snapshot->widths, "width") ||
        !load_section(SectionId::LanePoints, sizeof(PointRecord), &snapshot->lane_points, "lane point") ||
        !load_section(SectionId::BorderPoints, sizeof(PointRecord), &snapshot->border_points, "border point") ||
        !load_section(SectionId::RoadMarks, sizeof(RoadMarkRecord), &snapshot->road_marks, "road mark") ||
        !load_section(SectionId::RoadMarkPoints, sizeof(PointRecord),
                      &snapshot->road_mark_points, "road mark point") ||
        !load_section(SectionId::ReferencePoints, sizeof(ReferencePointRecord),
                      &snapshot->reference_points, "reference point") ||
        !load_section(SectionId::LogicPoints, sizeof(PointRecord), &snapshot->logic_points, "logic point") ||
        !load_section(SectionId::LaneLinks, sizeof(LinkRecord), &snapshot->lane_links, "lane link") ||
        !load_section(SectionId::RoutingEdges, sizeof(LinkRecord),
                      &snapshot->routing_edges, "routing edge") ||
        !load_section(SectionId::Signals, sizeof(SignalRecord), &snapshot->signals, "signal") ||
        !load_section(SectionId::SignalLanes, sizeof(LaneRefRecord),
                      &snapshot->signal_lanes, "signal lane") ||
        !load_section(SectionId::Objects, sizeof(ObjectRecord), &snapshot->objects, "object") ||
        !load_section(SectionId::ObjectCorners, sizeof(ObjectCornerRecord),
                      &snapshot->object_corners, "object corner") ||
        !load_section(SectionId::ObjectRepeats, sizeof(ObjectRepeatRecord),
                      &snapshot->object_repeats, "object repeat") ||
        !load_section(SectionId::Route, sizeof(RouteRecord), &snapshot->route, "route"))
    {
        *snapshot = MapSnapshotV2{};
        return false;
    }

    if (header.road_count != snapshot->roads.size() ||
        header.route_count != snapshot->route.size())
    {
        *snapshot = MapSnapshotV2{};
        return Fail(error, "V2 header counts disagree with serialized records");
    }
    snapshot->has_route = (header.flags & kSnapshotFlagRoute) != 0U;
    snapshot->start_road_index = header.start_road_index;
    snapshot->goal_road_index = header.goal_road_index;
    snapshot->start_s = header.start_s;
    snapshot->start_t = header.start_t;
    snapshot->goal_s = header.goal_s;
    snapshot->goal_t = header.goal_t;
    if (!snapshot->Validate(error))
    {
        *snapshot = MapSnapshotV2{};
        return false;
    }
    return true;
}

std::size_t SectionIndex(const SectionId id)
{
    return static_cast<std::size_t>(id) - 1U;
}

const char* SectionName(const SectionId id)
{
    switch (id)
    {
    case SectionId::Strings: return "strings";
    case SectionId::Roads: return "roads";
    case SectionId::LaneSections: return "lane-sections";
    case SectionId::Lanes: return "lanes";
    case SectionId::Widths: return "widths";
    case SectionId::LanePoints: return "lane-points";
    case SectionId::BorderPoints: return "border-points";
    case SectionId::RoadMarks: return "road-marks";
    case SectionId::RoadMarkPoints: return "road-mark-points";
    case SectionId::ReferencePoints: return "reference-points";
    case SectionId::LogicPoints: return "logic-points";
    case SectionId::LaneLinks: return "lane-links";
    case SectionId::RoutingEdges: return "routing-edges";
    case SectionId::Signals: return "signals";
    case SectionId::SignalLanes: return "signal-lanes";
    case SectionId::Objects: return "objects";
    case SectionId::ObjectCorners: return "object-corners";
    case SectionId::ObjectRepeats: return "object-repeats";
    case SectionId::Route: return "route";
    case SectionId::Count: break;
    }
    return "unknown";
}

} // namespace v2
} // namespace newmap
