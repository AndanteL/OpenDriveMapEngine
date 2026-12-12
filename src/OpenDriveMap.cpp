#include "OpenDriveMap.h"
#include "Geometries/Arc.h"
#include "Geometries/CubicSpline.h"
#include "Geometries/Line.h"
#include "Geometries/ParamPoly3.h"
#include "Geometries/RoadGeometry.h"
#include "Geometries/Spiral.h"
#include "Junction.h"
#include "Lane.h"
#include "LaneSection.h"
#include "LaneTopology.h"
#include "LaneValidityRecord.h"
#include "Log.h"
#include "Math.hpp"
#include "RefLine.h"
#include "Road.h"
#include "RoadMark.h"
#include "RoadObject.h"
#include "RoadSignal.h"
#include "Utils.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <stdio.h>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace odr
{
namespace
{
bool parse_strict_finite_double_attribute(const pugi::xml_attribute& attribute,
                                          double* value);

template<typename Map>
std::string make_unique_id(const Map& entries, const std::string& requested_id, const char* element_name)
{
    if (requested_id.empty())
    {
        log_msg(LogLevel::Error, "%s has an empty required id; element skipped", element_name);
        return "";
    }
    if (entries.find(requested_id) == entries.end())
        return requested_id;

    log_msg(LogLevel::Error, "%s id '%s' is duplicated; duplicate skipped",
            element_name, requested_id.c_str());
    return "";
}

bool parse_optional_finite_double_attribute(const pugi::xml_node& node,
                                            const char* name,
                                            const double default_value,
                                            double* value)
{
    if (value == nullptr)
        return false;
    const pugi::xml_attribute attribute = node.attribute(name);
    if (!attribute)
    {
        *value = default_value;
        return true;
    }
    return parse_strict_finite_double_attribute(attribute, value);
}

bool parse_optional_uint32_attribute(const pugi::xml_node& node,
                                     const char* name,
                                     const std::uint32_t default_value,
                                     std::uint32_t* value)
{
    if (value == nullptr)
        return false;
    const pugi::xml_attribute attribute = node.attribute(name);
    if (!attribute)
    {
        *value = default_value;
        return true;
    }
    const char* text = attribute.value();
    if (text == nullptr || *text == '\0')
        return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long long parsed = std::strtoull(text, &end, 10);
    if (errno == ERANGE || end == text || *end != '\0' ||
        parsed > std::numeric_limits<std::uint32_t>::max())
        return false;
    *value = static_cast<std::uint32_t>(parsed);
    return true;
}

bool has_finite_geometry_header(const pugi::xml_node& node)
{
    const char* required_attributes[] = {"s", "x", "y", "hdg", "length"};
    for (const char* attribute_name : required_attributes)
    {
        double value = 0.0;
        if (!parse_strict_finite_double_attribute(
                node.attribute(attribute_name), &value))
            return false;
    }
    return true;
}

bool validate_lane_references(
    const std::map<std::string, Road>& roads,
    const std::map<std::string, Junction>& junctions,
    std::string* error)
{
    const auto fail = [error](const std::string& message) {
        if (error)
            *error = message;
        return false;
    };

    for (const auto& road_entry : roads)
    {
        const Road& road = road_entry.second;
        for (auto section = road.s_to_lanesection.begin();
             section != road.s_to_lanesection.end(); ++section)
        {
            const auto next = std::next(section);
            const bool at_road_begin =
                section == road.s_to_lanesection.begin();
            const bool at_road_end =
                next == road.s_to_lanesection.end();
            for (const auto& lane_entry : section->second.id_to_lane)
            {
                const Lane& lane = lane_entry.second;
                for (const bool successor : {false, true})
                {
                    const pugi::xml_node declaration = lane.xml_node.child(
                        "link").child(successor ? "successor" : "predecessor");
                    const int target_id = successor ? lane.successor
                                                   : lane.predecessor;
                    if (!declaration || target_id == 0)
                        continue;
                    const char* relation = successor ? "successor" : "predecessor";
                    if (lane.id == 0)
                        return fail("OpenDRIVE road " + road.id +
                                    " center lane has a " + relation +
                                    " lane reference, which is not routable");

                    if ((successor && !at_road_end) ||
                        (!successor && !at_road_begin))
                    {
                        const LaneSection& target_section = successor
                            ? next->second : std::prev(section)->second;
                        if (target_section.id_to_lane.count(target_id) == 0)
                            return fail("OpenDRIVE road " + road.id +
                                        " lane " + std::to_string(lane.id) +
                                        " " + relation + " references missing lane " +
                                        std::to_string(target_id) +
                                        " in the adjacent laneSection");
                        continue;
                    }

                    const RoadLink& link = successor ? road.successor
                                                     : road.predecessor;
                    if (link.type == RoadLink::Type_None)
                        return fail("OpenDRIVE road " + road.id + " lane " +
                                    std::to_string(lane.id) + " " + relation +
                                    " has no road-level target at the road boundary");
                    if (link.type == RoadLink::Type_Road)
                    {
                        const auto target_road = roads.find(link.id);
                        // Missing road ids are diagnosed by the road-link
                        // validator; avoid a duplicate, less specific error.
                        if (target_road == roads.end() ||
                            target_road->second.s_to_lanesection.empty())
                            continue;
                        const LaneSection& target_section =
                            link.contact_point == RoadLink::ContactPoint_Start
                                ? target_road->second.s_to_lanesection.begin()->second
                                : target_road->second.s_to_lanesection.rbegin()->second;
                        if (target_section.id_to_lane.count(target_id) == 0)
                            return fail("OpenDRIVE road " + road.id + " lane " +
                                        std::to_string(lane.id) + " " + relation +
                                        " references missing lane " +
                                        std::to_string(target_id) + " on road " +
                                        link.id + " at its declared contactPoint");
                    }
                }
            }
        }
    }

    for (const auto& junction_entry : junctions)
    {
        const Junction& junction = junction_entry.second;
        for (const auto& connection_entry : junction.id_to_connection)
        {
            const JunctionConnection& connection = connection_entry.second;
            const auto incoming = roads.find(connection.incoming_road);
            const auto connecting = roads.find(connection.connecting_road);
            if (incoming == roads.end() || connecting == roads.end() ||
                incoming->second.s_to_lanesection.empty() ||
                connecting->second.s_to_lanesection.empty() ||
                connection.contact_point == JunctionConnection::ContactPoint_None)
                continue;
            const LaneSection* incoming_section = nullptr;
            for (const bool at_begin : {true, false})
            {
                const RoadLink& link = at_begin ? incoming->second.predecessor
                                                : incoming->second.successor;
                if (link.type == RoadLink::Type_Junction &&
                    link.id == junction.id)
                {
                    if (incoming_section != nullptr)
                        return fail("OpenDRIVE junction " + junction.id +
                                    " connection " + connection.id +
                                    " has an ambiguous incoming road endpoint");
                    incoming_section = at_begin
                        ? &incoming->second.s_to_lanesection.begin()->second
                        : &incoming->second.s_to_lanesection.rbegin()->second;
                }
            }
            if (incoming_section == nullptr)
                return fail("OpenDRIVE junction " + junction.id +
                            " connection " + connection.id +
                            " incomingRoad does not declare a matching road-to-junction link");
            const LaneSection& connecting_section =
                connection.contact_point == JunctionConnection::ContactPoint_Start
                    ? connecting->second.s_to_lanesection.begin()->second
                    : connecting->second.s_to_lanesection.rbegin()->second;
            for (const JunctionLaneLink& lane_link : connection.lane_links)
            {
                if (lane_link.from == 0 || lane_link.to == 0)
                    return fail("OpenDRIVE junction " + junction.id +
                                " connection " + connection.id +
                                " laneLink must not use center lane 0");
                if (incoming_section->id_to_lane.count(lane_link.from) == 0)
                    return fail("OpenDRIVE junction " + junction.id +
                                " connection " + connection.id +
                                " laneLink references missing incoming lane " +
                                std::to_string(lane_link.from));
                if (connecting_section.id_to_lane.count(lane_link.to) == 0)
                    return fail("OpenDRIVE junction " + junction.id +
                                " connection " + connection.id +
                                " laneLink references missing connecting lane " +
                                std::to_string(lane_link.to));
            }
        }
    }
    return true;
}

bool has_finite_polynomial(const Poly3& polynomial)
{
    return std::isfinite(polynomial.a) && std::isfinite(polynomial.b) &&
           std::isfinite(polynomial.c) && std::isfinite(polynomial.d);
}

bool has_finite_spline(const CubicSpline& spline)
{
    for (const auto& entry : spline.s0_to_poly)
        if (!std::isfinite(entry.first) || !has_finite_polynomial(entry.second))
            return false;
    return true;
}

bool parse_strict_int_attribute(const pugi::xml_attribute& attribute, int* value)
{
    if (!attribute || value == nullptr)
        return false;
    const char* text = attribute.value();
    if (text == nullptr || *text == '\0')
        return false;
    errno = 0;
    char* end = nullptr;
    const long long parsed = std::strtoll(text, &end, 10);
    if (errno == ERANGE || end == text || *end != '\0' ||
        parsed < std::numeric_limits<int>::min() ||
        parsed > std::numeric_limits<int>::max())
        return false;
    *value = static_cast<int>(parsed);
    return true;
}

bool parse_strict_finite_double_attribute(const pugi::xml_attribute& attribute,
                                          double* value)
{
    if (!attribute || value == nullptr)
        return false;
    const char* text = attribute.value();
    if (text == nullptr || *text == '\0')
        return false;
    errno = 0;
    char* end = nullptr;
    const double parsed = std::strtod(text, &end);
    if (errno == ERANGE || end == text || *end != '\0' ||
        !std::isfinite(parsed))
        return false;
    *value = parsed;
    return true;
}

bool is_known_lane_type(const std::string& type)
{
    static const std::set<std::string> known_types{
        "none", "driving", "stop", "shoulder", "biking", "sidewalk",
        "border", "restricted", "parking", "median", "special1",
        "special2", "special3", "roadWorks", "tram", "rail", "entry",
        "exit", "offRamp", "onRamp", "connectingRamp", "bidirectional",
        "curb", "taxi", "HOV", "mwyEntry", "mwyExit"};
    return known_types.count(type) != 0;
}

bool validate_basic_road_semantics(const Road& road, std::string* error)
{
    const auto fail = [&](const std::string& detail) {
        if (error)
            *error = "OpenDRIVE road " + road.id + " " + detail;
        return false;
    };
    if (!std::isfinite(road.length) || road.length <= 0.0)
        return fail("does not have a finite positive length");
    if (road.ref_line.s0_to_geometry.empty())
        return fail("does not contain a usable planView geometry");

    // RefLine lookup/approximation uses the same absolute tolerance. The
    // validator must never accept a gap that downstream sampling rejects.
    constexpr double tolerance = 1e-7;
    double covered_until = 0.0;
    for (const auto& entry : road.ref_line.s0_to_geometry)
    {
        const RoadGeometry* geometry = entry.second.get();
        if (!geometry || !std::isfinite(entry.first) ||
            !std::isfinite(geometry->s0) || !std::isfinite(geometry->x0) ||
            !std::isfinite(geometry->y0) || !std::isfinite(geometry->hdg0) ||
            !std::isfinite(geometry->length) || geometry->length <= 0.0)
            return fail("contains a non-finite or non-positive planView geometry");
        if (std::abs(entry.first - geometry->s0) > tolerance ||
            std::abs(geometry->s0 - covered_until) > tolerance)
            return fail("contains a gap, overlap, or inconsistent planView s key");
        const double geometry_end = geometry->s0 + geometry->length;
        if (!std::isfinite(geometry_end))
            return fail("has a planView extent that overflows");
        for (const double s : {geometry->s0,
                               geometry->s0 + 0.5 * geometry->length,
                               geometry_end})
        {
            const Vec3D point = road.ref_line.get_xyz(
                std::max(0.0, std::min(road.length, s)));
            const Vec3D gradient = road.ref_line.get_grad(
                std::max(0.0, std::min(road.length, s)));
            if (!std::isfinite(point[0]) || !std::isfinite(point[1]) ||
                !std::isfinite(point[2]) || !std::isfinite(gradient[0]) ||
                !std::isfinite(gradient[1]) || !std::isfinite(gradient[2]) ||
                norm(gradient) <= std::numeric_limits<double>::epsilon())
                return fail("produces non-finite reference-line coordinates");
        }
        covered_until = geometry_end;
    }
    if (std::abs(covered_until - road.length) > tolerance)
        return fail("planView geometries do not cover the declared road length");

    if (!has_finite_spline(road.ref_line.elevation_profile) ||
        !has_finite_spline(road.lane_offset) ||
        !has_finite_spline(road.superelevation) ||
        !has_finite_spline(road.crossfall))
        return fail("contains non-finite profile coefficients");
    if (road.s_to_lanesection.empty())
        return fail("does not contain a usable laneSection");
    if (std::abs(road.s_to_lanesection.begin()->first) > tolerance)
        return fail("does not begin its first laneSection at s=0");

    for (const auto& section_entry : road.s_to_lanesection)
    {
        const LaneSection& section = section_entry.second;
        const double section_end = road.get_lanesection_end(section);
        if (!std::isfinite(section.s0) || !std::isfinite(section_end) ||
            section_end <= section.s0 || section_end > road.length + tolerance)
            return fail("contains an invalid or zero-length laneSection");
        if (section.id_to_lane.count(0) == 0)
            return fail("contains a laneSection without the required center lane 0");
        if (!section.id_to_lane.empty())
        {
            for (auto lane = std::next(section.id_to_lane.begin());
                 lane != section.id_to_lane.end(); ++lane)
            {
                const auto previous = std::prev(lane);
                if (previous->first == std::numeric_limits<int>::max() ||
                    lane->first != previous->first + 1)
                    return fail("contains non-contiguous lane ids");
            }
        }
        for (const auto& lane_entry : section.id_to_lane)
        {
            const Lane& lane = lane_entry.second;
            if (!has_finite_spline(lane.lane_width) ||
                !has_finite_spline(lane.lane_border) ||
                !has_finite_spline(lane.outer_border))
                return fail("contains non-finite lane width/border coefficients");
            const CubicSpline& declared_width =
                !lane.lane_width.empty() ? lane.lane_width : lane.lane_border;
            if (!declared_width.empty() &&
                std::abs(declared_width.s0_to_poly.begin()->first - section.s0) >
                    tolerance)
                return fail("contains a lane width/border that does not begin at its laneSection");
            if (lane.id != 0)
            {
                const auto inner =
                    section.id_to_lane.find(lane.id > 0 ? lane.id - 1 : lane.id + 1);
                if (inner == section.id_to_lane.end())
                    return fail("contains a lane without its inner neighbour");
                CubicSpline effective_width =
                    lane.id > 0
                        ? lane.outer_border.add(inner->second.outer_border.negate())
                        : inner->second.outer_border.add(lane.outer_border.negate());
                const double minimum_width =
                    -effective_width.negate().get_max(section.s0, section_end);
                if (!std::isfinite(minimum_width) || minimum_width < -1e-9)
                    return fail("contains a negative or non-finite lane width");
            }
            for (const RoadMarkGroup& group : lane.roadmark_groups)
            {
                if (!std::isfinite(group.width) || !std::isfinite(group.height) ||
                    !std::isfinite(group.s_offset))
                    return fail("contains non-finite road-mark geometry");
                for (const RoadMarksLine& line : group.roadmark_lines)
                    if (!std::isfinite(line.width) || !std::isfinite(line.length) ||
                        !std::isfinite(line.space) || !std::isfinite(line.t_offset) ||
                        !std::isfinite(line.s_offset))
                        return fail("contains non-finite road-mark line geometry");
            }
            for (const double s : {section.s0, section_end})
                if (!std::isfinite(lane.outer_border.get(s)))
                    return fail("produces a non-finite lane border");
        }
    }

    for (const auto& signal_entry : road.id_to_signal)
    {
        const RoadSignal& signal = signal_entry.second;
        if (!std::isfinite(signal.s0) || signal.s0 < 0.0 ||
            signal.s0 > road.length || !std::isfinite(signal.t0) ||
            !std::isfinite(signal.zOffset) || !std::isfinite(signal.value) ||
            !std::isfinite(signal.height) || !std::isfinite(signal.width) ||
            !std::isfinite(signal.hOffset) || !std::isfinite(signal.pitch) ||
            !std::isfinite(signal.roll) || signal.height < 0.0 ||
            signal.width < 0.0)
            return fail("contains invalid signal geometry/value data");
        if (signal.orientation != "+" && signal.orientation != "-" &&
            signal.orientation != "none" && !signal.orientation.empty())
            return fail("contains a signal with invalid orientation");
        std::size_t declared_validities = 0;
        for (const pugi::xml_node& validity :
             signal.xml_node.children("validity"))
        {
            ++declared_validities;
            int from_lane = 0;
            int to_lane = 0;
            if (!parse_strict_int_attribute(validity.attribute("fromLane"),
                                            &from_lane) ||
                !parse_strict_int_attribute(validity.attribute("toLane"),
                                            &to_lane) ||
                from_lane > to_lane)
                return fail("contains an invalid signal lane-validity record");
        }
        if (declared_validities != signal.lane_validities.size())
            return fail("could not preserve every signal lane-validity record");
    }
    return true;
}
} // namespace

std::vector<LaneValidityRecord> extract_lane_validity_records(const pugi::xml_node& xml_node)
{
    std::vector<LaneValidityRecord> lane_validities;
    for (const auto& validity_node : xml_node.children("validity"))
    {
        if (!validity_node.attribute("fromLane") || !validity_node.attribute("toLane"))
        {
            log_msg(LogLevel::Warn, "lane validity record is missing fromLane/toLane and was ignored");
            continue;
        }

        int from_lane = 0;
        int to_lane = 0;
        if (!parse_strict_int_attribute(validity_node.attribute("fromLane"),
                                        &from_lane) ||
            !parse_strict_int_attribute(validity_node.attribute("toLane"),
                                        &to_lane))
        {
            log_msg(LogLevel::Warn, "lane validity record contains a non-integer lane id and was ignored");
            continue;
        }

        LaneValidityRecord lane_validity{from_lane, to_lane};
        lane_validity.xml_node = validity_node;

        // fromLane should not be greater than toLane, since the standard defines them as follows:
        // fromLane - the minimum ID of lanes for which the object is valid
        // toLane - the maximum ID of lanes for which the object is valid
        // Do not manufacture center-lane applicability for an invalid record.
        if (lane_validity.from_lane > lane_validity.to_lane)
        {
            log_msg(LogLevel::Warn, "lane validity record has fromLane > toLane and was ignored");
            continue;
        }

        lane_validities.push_back(std::move(lane_validity));
    }
    return lane_validities;
}

OpenDriveMap::OpenDriveMap(const std::string& xodr_file,
                           const bool         center_map,
                           const bool         with_road_objects,
                           const bool         with_lateral_profile,
                           const bool         with_lane_height,
                           const bool         abs_z_for_for_local_road_obj_outline,
                           const bool         fix_spiral_edge_cases,
                           const bool         with_road_signals) :
    xodr_file(xodr_file)
{
    this->xml_parse_result = this->xml_doc.load_file(xodr_file.c_str());
    if (!this->xml_parse_result)
    {
        this->parse_error_ = string_format("XML parse failed at byte offset %lld: %s",
                                           static_cast<long long>(this->xml_parse_result.offset),
                                           this->xml_parse_result.description());
        log_msg(LogLevel::Error, "%s", this->parse_error_.c_str());
        return;
    }

    const pugi::xml_node odr_node = this->xml_doc.child("OpenDRIVE");
    if (!odr_node)
    {
        this->parse_error_ = "XML document does not contain an <OpenDRIVE> root element";
        log_msg(LogLevel::Error, "%s", this->parse_error_.c_str());
        return;
    }
    this->valid_ = true;
    const auto record_structural_error = [&](const std::string& message) {
        this->valid_ = false;
        if (this->parse_error_.empty())
            this->parse_error_ = message;
        log_msg(LogLevel::Error, "%s", message.c_str());
    };

    if (const auto geoReference_node = odr_node.child("header").child("geoReference"))
        this->proj4 = geoReference_node.text().as_string("");

    std::size_t cnt = 1;
    if (center_map)
    {
        for (const pugi::xml_node road_node : odr_node.children("road"))
        {
            for (const pugi::xml_node geometry_hdr_node : road_node.child("planView").children("geometry"))
            {
                const double x0 = geometry_hdr_node.attribute("x").as_double(0.0);
                this->x_offs = this->x_offs + ((x0 - this->x_offs) / cnt);
                const double y0 = geometry_hdr_node.attribute("y").as_double(0.0);
                this->y_offs = this->y_offs + ((y0 - this->y_offs) / cnt);
                cnt++;
            }
        }
    }

    for (const pugi::xml_node junction_node : odr_node.children("junction"))
    {
        /* make junction */
        const std::string junction_id = make_unique_id(this->id_to_junction, junction_node.attribute("id").as_string(""), "junction");
        if (junction_id.empty())
        {
            record_structural_error("OpenDRIVE contains a junction with an empty or duplicate required id");
            continue;
        }

        Junction& junction =
            this->id_to_junction.insert({junction_id, Junction(junction_node.attribute("name").as_string(""), junction_id)}).first->second;
        junction.xml_node = junction_node;

        for (const pugi::xml_node connection_node : junction_node.children("connection"))
        {
            const std::string contact_point_str = connection_node.attribute("contactPoint").as_string("");
            JunctionConnection::ContactPoint junction_conn_contact_point = JunctionConnection::ContactPoint_None;
            if (contact_point_str == "start")
                junction_conn_contact_point = JunctionConnection::ContactPoint_Start;
            else if (contact_point_str == "end")
                junction_conn_contact_point = JunctionConnection::ContactPoint_End;
            else
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " connection has a missing or invalid contactPoint '" +
                                        contact_point_str + "'");

            const std::string junction_connection_id =
                make_unique_id(junction.id_to_connection, connection_node.attribute("id").as_string(""), "junction connection");
            if (junction_connection_id.empty())
            {
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " contains a connection with an empty or duplicate required id");
                continue;
            }
            JunctionConnection& junction_connection = junction.id_to_connection
                                                          .insert({junction_connection_id,
                                                                   JunctionConnection(junction_connection_id,
                                                                                      connection_node.attribute("incomingRoad").as_string(""),
                                                                                      connection_node.attribute("connectingRoad").as_string(""),
                                                                                      junction_conn_contact_point)})
                                                          .first->second;

            for (const pugi::xml_node lane_link_node : connection_node.children("laneLink"))
            {
                int from_lane = 0;
                int to_lane = 0;
                if (!parse_strict_int_attribute(lane_link_node.attribute("from"),
                                                &from_lane) ||
                    !parse_strict_int_attribute(lane_link_node.attribute("to"),
                                                &to_lane))
                {
                    record_structural_error("OpenDRIVE junction " + junction.id +
                                            " contains a laneLink with a missing or non-integer lane id");
                    continue;
                }
                const JunctionLaneLink lane_link(from_lane, to_lane);
                junction_connection.lane_links.insert(lane_link);
            }
        }

        const std::size_t num_conns = junction.id_to_connection.size();
        ODR_CHECK(num_conns > 0, "Junction::connections == 0");
        if (num_conns < 1)
            continue;

        for (const pugi::xml_node priority_node : junction_node.children("priority"))
        {
            const JunctionPriority junction_priority(priority_node.attribute("high").as_string(""), priority_node.attribute("low").as_string(""));
            junction.priorities.insert(junction_priority);
        }

        for (const pugi::xml_node controller_node : junction_node.children("controller"))
        {
            const std::string junction_controller_id =
                make_unique_id(junction.id_to_controller,
                               controller_node.attribute("id").as_string(""),
                               "junction controller");
            if (junction_controller_id.empty())
            {
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " contains a controller with an empty or duplicate required id");
                continue;
            }
            std::uint32_t controller_sequence = 0;
            if (!parse_optional_uint32_attribute(controller_node, "sequence",
                                                 0, &controller_sequence))
            {
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " controller " + junction_controller_id +
                                        " has an invalid sequence");
                continue;
            }
            junction.id_to_controller.insert({junction_controller_id,
                                              JunctionController(junction_controller_id,
                                                                 controller_node.attribute("type").as_string(""),
                                                                 controller_sequence)});
        }
    }

    for (const pugi::xml_node road_node : odr_node.children("road"))
    {
        /* make road */
        const std::string road_id = make_unique_id(this->id_to_road, road_node.attribute("id").as_string(""), "road");
        if (road_id.empty())
        {
            record_structural_error("OpenDRIVE contains a road with an empty or duplicate required id");
            continue;
        }

        std::string rule_str = std::string(road_node.attribute("rule").as_string("RHT"));
        std::transform(rule_str.begin(), rule_str.end(), rule_str.begin(), [](unsigned char c) { return std::tolower(c); });
        ODR_CHECK_AND_REPAIR(rule_str == "rht" || rule_str == "lht", "road::rule invalid value", rule_str = "rht");
        const bool is_left_hand_traffic = (rule_str == "lht");

        double road_length = 0.0;
        if (!parse_strict_finite_double_attribute(
                road_node.attribute("length"), &road_length) ||
            road_length <= 0.0)
        {
            record_structural_error("OpenDRIVE road " + road_id +
                                    " has a missing, non-finite, or non-positive length");
            continue;
        }

        Road& road = this->id_to_road
                         .insert({road_id,
                                  Road(road_id,
                                       road_length,
                                       road_node.attribute("junction").as_string(""),
                                       road_node.attribute("name").as_string(""),
                                       is_left_hand_traffic)})
                         .first->second;
        road.xml_node = road_node;

        /* parse road links */
        for (const bool is_predecessor : {true, false})
        {
            const pugi::xml_node road_link_node =
                is_predecessor ? road_node.child("link").child("predecessor") : road_node.child("link").child("successor");
            if (road_link_node)
            {
                RoadLink& link = is_predecessor ? road.predecessor : road.successor;
                link.id = road_link_node.attribute("elementId").as_string("");

                const std::string type_str = road_link_node.attribute("elementType").as_string("");
                if (type_str == "road")
                    link.type = RoadLink::Type_Road;
                else if (type_str == "junction")
                    link.type = RoadLink::Type_Junction;
                else
                {
                    link.type = RoadLink::Type_None;
                    record_structural_error("OpenDRIVE road " + road.id +
                                            " link has a missing or invalid elementType '" +
                                            type_str + "'");
                }

                if (link.type == RoadLink::Type_Road)
                {
                    const std::string contact_point_str = road_link_node.attribute("contactPoint").as_string("");
                    if (contact_point_str == "start")
                        link.contact_point = RoadLink::ContactPoint_Start;
                    else if (contact_point_str == "end")
                        link.contact_point = RoadLink::ContactPoint_End;
                    else
                        record_structural_error("OpenDRIVE road " + road.id +
                                                " link to road " + link.id +
                                                " has a missing or invalid contactPoint '" +
                                                contact_point_str + "'");
                }

                link.xml_node = road_link_node;
            }
        }

        /* parse road neighbors */
        for (const pugi::xml_node road_neighbor_node : road_node.child("link").children("neighbor"))
        {
            const std::string road_neighbor_id = road_neighbor_node.attribute("elementId").as_string("");
            const std::string road_neighbor_side = road_neighbor_node.attribute("side").as_string("");
            const std::string road_neighbor_direction = road_neighbor_node.attribute("direction").as_string("");
            RoadNeighbor      road_neighbor(road_neighbor_id, road_neighbor_side, road_neighbor_direction);
            road_neighbor.xml_node = road_neighbor_node;
            road.neighbors.push_back(road_neighbor);
        }

        /* parse road type and speed */
        for (const pugi::xml_node road_type_node : road_node.children("type"))
        {
            double            s = road_type_node.attribute("s").as_double(0.0);
            const std::string type = road_type_node.attribute("type").as_string("");

            ODR_CHECK_AND_REPAIR(s >= 0, "road::type::s < 0", s = 0);

            road.s_to_type[s] = type;
            if (const pugi::xml_node node = road_type_node.child("speed"))
            {
                const std::string speed_record_max = node.attribute("max").as_string("");
                const std::string speed_record_unit = node.attribute("unit").as_string("");
                SpeedRecord       speed_record(speed_record_max, speed_record_unit);
                speed_record.xml_node = node;
                road.s_to_speed.insert({s, speed_record});
            }
        }

        /* make ref_line - parse road geometries */
        for (const pugi::xml_node geometry_hdr_node : road_node.child("planView").children("geometry"))
        {
            if (!has_finite_geometry_header(geometry_hdr_node))
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " contains a geometry with missing or non-finite required attributes");
                continue;
            }

            double       s0 = geometry_hdr_node.attribute("s").as_double(0.0);
            const double x0 = geometry_hdr_node.attribute("x").as_double(0.0) - this->x_offs;
            const double y0 = geometry_hdr_node.attribute("y").as_double(0.0) - this->y_offs;
            const double hdg0 = geometry_hdr_node.attribute("hdg").as_double(0.0);
            double       length = geometry_hdr_node.attribute("length").as_double(0.0);

            if (s0 < 0)
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " contains geometry with s < 0");
                continue;
            }
            if (length <= 0)
            {
                // Some deployed exporters emit zero-length placeholder
                // geometries at an already covered s. They have no geometric
                // extent, so omit them from the normalized model. Legacy V1
                // metadata is generated from that model as well.
                log_msg(LogLevel::Warn,
                        "road %s contains zero-length placeholder geometry at s %.9f; placeholder omitted",
                        road_id.c_str(), s0);
                continue;
            }
            if (road.ref_line.s0_to_geometry.find(s0) != road.ref_line.s0_to_geometry.end())
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " contains duplicate planView geometry s " +
                                        std::to_string(s0));
                continue;
            }

            pugi::xml_node geometry_node;
            for (const char* geometry_name : {"line", "spiral", "arc", "paramPoly3", "poly3"})
            {
                if (geometry_hdr_node.child(geometry_name))
                {
                    if (geometry_node)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " geometry at s " + std::to_string(s0) +
                                                " contains multiple geometry definitions");
                        geometry_node = pugi::xml_node();
                        break;
                    }
                    geometry_node = geometry_hdr_node.child(geometry_name);
                }
            }
            if (!geometry_node)
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " geometry at s " + std::to_string(s0) +
                                        " has no single supported geometry definition");
                continue;
            }
            const std::string    geometry_type = geometry_node.name();
            if (geometry_type == "line")
            {
                road.ref_line.s0_to_geometry[s0] = std::make_unique<Line>(s0, x0, y0, hdg0, length);
            }
            else if (geometry_type == "spiral")
            {
                const double curv_start = geometry_node.attribute("curvStart").as_double(NAN);
                const double curv_end = geometry_node.attribute("curvEnd").as_double(NAN);
                if (!std::isfinite(curv_start) || !std::isfinite(curv_end))
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " spiral at s " + std::to_string(s0) +
                                            " has invalid curvature");
                    continue;
                }
                if (!fix_spiral_edge_cases)
                {
                    road.ref_line.s0_to_geometry[s0] = std::make_unique<Spiral>(s0, x0, y0, hdg0, length, curv_start, curv_end);
                }
                else
                {
                    if (std::abs(curv_start) < 1e-6 && std::abs(curv_end) < 1e-6)
                    {
                        // In effect a line
                        road.ref_line.s0_to_geometry[s0] = std::make_unique<Line>(s0, x0, y0, hdg0, length);
                    }
                    else if (std::abs(curv_end - curv_start) < 1e-6)
                    {
                        // In effect an arc
                        road.ref_line.s0_to_geometry[s0] = std::make_unique<Arc>(s0, x0, y0, hdg0, length, curv_start);
                    }
                    else
                    {
                        // True spiral
                        road.ref_line.s0_to_geometry[s0] = std::make_unique<Spiral>(s0, x0, y0, hdg0, length, curv_start, curv_end);
                    }
                }
            }
            else if (geometry_type == "arc")
            {
                const double curvature = geometry_node.attribute("curvature").as_double(NAN);
                if (!std::isfinite(curvature))
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " arc at s " + std::to_string(s0) +
                                            " has invalid curvature");
                    continue;
                }
                road.ref_line.s0_to_geometry[s0] = std::make_unique<Arc>(s0, x0, y0, hdg0, length, curvature);
            }
            else if (geometry_type == "paramPoly3")
            {
                const double aU = geometry_node.attribute("aU").as_double(NAN);
                const double bU = geometry_node.attribute("bU").as_double(NAN);
                const double cU = geometry_node.attribute("cU").as_double(NAN);
                const double dU = geometry_node.attribute("dU").as_double(NAN);
                const double aV = geometry_node.attribute("aV").as_double(NAN);
                const double bV = geometry_node.attribute("bV").as_double(NAN);
                const double cV = geometry_node.attribute("cV").as_double(NAN);
                const double dV = geometry_node.attribute("dV").as_double(NAN);

                const double coefficients[] = {aU, bU, cU, dU, aV, bV, cV, dV};
                if (std::any_of(std::begin(coefficients), std::end(coefficients), [](double coefficient) { return !std::isfinite(coefficient); }))
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " paramPoly3 at s " + std::to_string(s0) +
                                            " has missing or non-finite coefficients");
                    continue;
                }

                bool pRange_normalized = true;
                if (geometry_node.attribute("pRange") || geometry_hdr_node.attribute("pRange"))
                {
                    std::string pRange_str = geometry_node.attribute("pRange") ? geometry_node.attribute("pRange").as_string("")
                                                                               : geometry_hdr_node.attribute("pRange").as_string("");
                    std::transform(pRange_str.begin(), pRange_str.end(), pRange_str.begin(), [](unsigned char c) { return std::tolower(c); });
                    if (pRange_str == "arclength")
                        pRange_normalized = false;
                    else if (pRange_str != "normalized")
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " paramPoly3 at s " + std::to_string(s0) +
                                                " has invalid pRange '" + pRange_str + "'");
                        continue;
                    }
                }
                road.ref_line.s0_to_geometry[s0] =
                    std::make_unique<ParamPoly3>(s0, x0, y0, hdg0, length, aU, bU, cU, dU, aV, bV, cV, dV, pRange_normalized);
            }
            else if (geometry_type == "poly3")
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " uses unsupported deprecated poly3 geometry at s " +
                                        std::to_string(s0));
                continue;
            }
            else
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " contains unsupported geometry type '" +
                                        geometry_type + "'");
                continue;
            }

            road.ref_line.s0_to_geometry.at(s0)->xml_node = geometry_node;
        }

        std::map<std::string /*x path query*/, CubicSpline&> cubic_spline_fields{{".//elevationProfile//elevation", road.ref_line.elevation_profile},
                                                                                 {".//lanes//laneOffset", road.lane_offset}};

        if (with_lateral_profile)
            cubic_spline_fields.insert({".//lateralProfile//superelevation", road.superelevation});

        /* parse elevation profiles, lane offsets, superelevation */
        for (auto entry : cubic_spline_fields)
        {
            /* handle splines not starting at s=0, assume value 0 until start */
            entry.second.s0_to_poly[0.0] = Poly3(0.0, 0.0, 0.0, 0.0, 0.0);
            bool zero_default_replaced = false;

            pugi::xpath_node_set nodes = road_node.select_nodes(entry.first.c_str());
            for (pugi::xpath_node node : nodes)
            {
                double s0 = 0.0;
                double a = 0.0;
                double b = 0.0;
                double c = 0.0;
                double d = 0.0;
                const bool valid_numeric =
                    parse_strict_finite_double_attribute(node.node().attribute("s"), &s0) &&
                    parse_strict_finite_double_attribute(node.node().attribute("a"), &a) &&
                    parse_strict_finite_double_attribute(node.node().attribute("b"), &b) &&
                    parse_strict_finite_double_attribute(node.node().attribute("c"), &c) &&
                    parse_strict_finite_double_attribute(node.node().attribute("d"), &d) &&
                    s0 >= 0.0 && s0 <= road.length;
                bool valid = valid_numeric;
                const auto existing = entry.second.s0_to_poly.find(s0);
                if (existing != entry.second.s0_to_poly.end() &&
                    !(s0 == 0.0 && !zero_default_replaced))
                    valid = false;
                if (!valid)
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " contains an invalid or duplicate profile polynomial");
                    continue;
                }
                entry.second.s0_to_poly[s0] = Poly3(s0, a, b, c, d);
                if (s0 == 0.0)
                    zero_default_replaced = true;

            }
        }

        /* parse crossfall - has extra attribute side */
        if (with_lateral_profile)
        {
            for (pugi::xml_node crossfall_node : road_node.child("lateralProfile").children("crossfall"))
            {
                double s0 = 0.0;
                double a = 0.0;
                double b = 0.0;
                double c = 0.0;
                double d = 0.0;

                if (!parse_strict_finite_double_attribute(crossfall_node.attribute("s"), &s0) ||
                    !parse_strict_finite_double_attribute(crossfall_node.attribute("a"), &a) ||
                    !parse_strict_finite_double_attribute(crossfall_node.attribute("b"), &b) ||
                    !parse_strict_finite_double_attribute(crossfall_node.attribute("c"), &c) ||
                    !parse_strict_finite_double_attribute(crossfall_node.attribute("d"), &d) ||
                    s0 < 0.0 || s0 > road.length ||
                    road.crossfall.s0_to_poly.count(s0) != 0)
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " contains an invalid or duplicate crossfall polynomial");
                    continue;
                }

                Poly3 crossfall_poly(s0, a, b, c, d);
                road.crossfall.s0_to_poly[s0] = crossfall_poly;
                if (const pugi::xml_attribute side = crossfall_node.attribute("side"))
                {
                    std::string side_str = side.as_string("");
                    std::transform(side_str.begin(), side_str.end(), side_str.begin(), [](unsigned char c) { return std::tolower(c); });
                    if (side_str == "left")
                        road.crossfall.sides[s0] = Crossfall::Side_Left;
                    else if (side_str == "right")
                        road.crossfall.sides[s0] = Crossfall::Side_Right;
                    else if (side_str != "both")
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " has an invalid crossfall side '" +
                                                side_str + "'");
                        road.crossfall.sides[s0] = Crossfall::Side_Both;
                    }
                    else
                        road.crossfall.sides[s0] = Crossfall::Side_Both;
                }
            }

            /* check for lateralProfile shape - not implemented yet */
            if (road_node.child("lateralProfile").child("shape"))
            {
                log_msg(LogLevel::Error, "Lateral Profile Shape not supported");
            }
        }

        /* parse road lane sections and lanes */
        for (const pugi::xml_node lanesection_node : road_node.child("lanes").children("laneSection"))
        {
            double s0 = 0.0;
            if (!parse_strict_finite_double_attribute(
                    lanesection_node.attribute("s"), &s0) ||
                s0 < 0 || s0 > road.length)
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " contains a laneSection with missing, non-finite, or out-of-range s");
                continue;
            }
            const auto lanesection_insert = road.s_to_lanesection.insert({s0, LaneSection(road_id, s0)});
            if (!lanesection_insert.second)
            {
                record_structural_error("OpenDRIVE road " + road_id +
                                        " contains duplicate laneSection s " +
                                        std::to_string(s0));
                continue;
            }
            LaneSection& lanesection = lanesection_insert.first->second;
            lanesection.xml_node = lanesection_node;

            for (const pugi::xpath_node lane_xpath_node : lanesection_node.select_nodes(".//lane"))
            {
                const pugi::xml_node lane_node = lane_xpath_node.node();
                int lane_id = 0;
                if (!parse_strict_int_attribute(lane_node.attribute("id"),
                                                &lane_id))
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " contains a lane with a missing or non-integer required id");
                    continue;
                }

                const std::string lane_type =
                    lane_node.attribute("type").as_string("");
                if (!is_known_lane_type(lane_type))
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " lane " + std::to_string(lane_id) +
                                            " has a missing or unsupported type '" +
                                            lane_type + "'");
                    continue;
                }

                const auto lane_insert =
                    lanesection.id_to_lane.insert({lane_id,
                                                   Lane(road_id,
                                                        s0,
                                                        lane_id,
                                                        lane_node.attribute("level").as_bool(false),
                                                        lane_type)});
                if (!lane_insert.second)
                {
                    record_structural_error("OpenDRIVE road " + road_id +
                                            " contains a duplicate lane id " +
                                            std::to_string(lane_id));
                    continue;
                }
                Lane& lane = lane_insert.first->second;

                if (const pugi::xml_node node = lane_node.child("link").child("predecessor"))
                {
                    if (!parse_strict_int_attribute(node.attribute("id"),
                                                    &lane.predecessor))
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " contains a lane predecessor with a missing or non-integer id");
                }
                if (const pugi::xml_node node = lane_node.child("link").child("successor"))
                {
                    if (!parse_strict_int_attribute(node.attribute("id"),
                                                    &lane.successor))
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " contains a lane successor with a missing or non-integer id");
                }
                lane.xml_node = lane_node;

                for (const pugi::xml_node lane_width_node : lane_node.children("width"))
                {
                    double s_offset = 0.0;
                    double a = 0.0;
                    double b = 0.0;
                    double c = 0.0;
                    double d = 0.0;
                    if (!parse_strict_finite_double_attribute(lane_width_node.attribute("sOffset"), &s_offset) ||
                        !parse_strict_finite_double_attribute(lane_width_node.attribute("a"), &a) ||
                        !parse_strict_finite_double_attribute(lane_width_node.attribute("b"), &b) ||
                        !parse_strict_finite_double_attribute(lane_width_node.attribute("c"), &c) ||
                        !parse_strict_finite_double_attribute(lane_width_node.attribute("d"), &d) ||
                        s_offset < 0.0)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " lane " + std::to_string(lane_id) +
                                                " contains invalid required width data");
                        continue;
                    }
                    Poly3 width_poly3(s0 + s_offset, a, b, c, d);

                    // OpenDRIVE Format Specification, Rev. 1.4, 3.3.1 General:
                    // "The reference line itself is defined as lane zero and must not have a width entry (i.e. its width must always be 0.0)."
                    if (lane_id == 0)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " center lane 0 must not contain width records");
                        continue;
                    }
                    if (!lane.lane_width.s0_to_poly.emplace(s0 + s_offset,
                                                            width_poly3).second)
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " lane " + std::to_string(lane_id) +
                                                " contains duplicate width sOffset " +
                                                std::to_string(s_offset));
                }

                for (const pugi::xml_node lane_border_node : lane_node.children("border"))
                {
                    double s_offset = 0.0;
                    double a = 0.0;
                    double b = 0.0;
                    double c = 0.0;
                    double d = 0.0;
                    if (!parse_strict_finite_double_attribute(lane_border_node.attribute("sOffset"), &s_offset) ||
                        !parse_strict_finite_double_attribute(lane_border_node.attribute("a"), &a) ||
                        !parse_strict_finite_double_attribute(lane_border_node.attribute("b"), &b) ||
                        !parse_strict_finite_double_attribute(lane_border_node.attribute("c"), &c) ||
                        !parse_strict_finite_double_attribute(lane_border_node.attribute("d"), &d) ||
                        s_offset < 0.0)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " lane " + std::to_string(lane_id) +
                                                " contains invalid required border data");
                        continue;
                    }
                    if (lane_id == 0)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " center lane 0 must not contain border records");
                        continue;
                    }
                    if (!lane.lane_border.s0_to_poly.emplace(
                            s0 + s_offset,
                            Poly3(s0 + s_offset, a, b, c, d)).second)
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " lane " + std::to_string(lane_id) +
                                                " contains duplicate border sOffset " +
                                                std::to_string(s_offset));
                }

                if (!lane.lane_width.empty() && !lane.lane_border.empty())
                    log_msg(LogLevel::Warn, "road %s lane %d defines both width and border; width takes precedence", road_id.c_str(), lane_id);

                if (with_lane_height)
                {
                    for (const pugi::xml_node lane_height_node : lane_node.children("height"))
                    {
                        double s_offset = 0.0;
                        double inner = 0.0;
                        double outer = 0.0;
                        if (!parse_strict_finite_double_attribute(lane_height_node.attribute("sOffset"), &s_offset) ||
                            !parse_strict_finite_double_attribute(lane_height_node.attribute("inner"), &inner) ||
                            !parse_strict_finite_double_attribute(lane_height_node.attribute("outer"), &outer) ||
                            s_offset < 0.0)
                        {
                            record_structural_error("OpenDRIVE road " + road_id +
                                                    " contains invalid required lane height data");
                            continue;
                        }
                        if (!lane.s_to_height_offset.insert(
                                {s0 + s_offset,
                                 HeightOffset(inner, outer)}).second)
                            record_structural_error("OpenDRIVE road " + road_id +
                                                    " lane " + std::to_string(lane_id) +
                                                    " contains duplicate height sOffset " +
                                                    std::to_string(s_offset));
                    }
                }

                std::set<double> roadmark_offsets;
                for (const pugi::xml_node roadmark_node : lane_node.children("roadMark"))
                {
                    double marking_width = -1.0;
                    double marking_height = 0.0;
                    double marking_s_offset = 0.0;
                    if (!parse_optional_finite_double_attribute(roadmark_node, "width", -1.0, &marking_width) ||
                        !parse_optional_finite_double_attribute(roadmark_node, "height", 0.0, &marking_height) ||
                        !parse_optional_finite_double_attribute(roadmark_node, "sOffset", 0.0, &marking_s_offset) ||
                        marking_s_offset < 0.0 || marking_height < 0.0)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " lane " + std::to_string(lane_id) +
                                                " contains invalid roadMark numeric data");
                        continue;
                    }
                    RoadMarkGroup roadmark_group(road_id,
                                                 s0,
                                                 lane_id,
                                                 marking_width,
                                                 marking_height,
                                                 marking_s_offset,
                                                 roadmark_node.attribute("type").as_string("none"),
                                                 roadmark_node.attribute("weight").as_string("standard"),
                                                 roadmark_node.attribute("color").as_string("standard"),
                                                 roadmark_node.attribute("material").as_string("standard"),
                                                 roadmark_node.attribute("laneChange").as_string("both"));
                    roadmark_group.xml_node = roadmark_node;
                    if (!roadmark_offsets.insert(marking_s_offset).second)
                    {
                        record_structural_error("OpenDRIVE road " + road_id +
                                                " lane " + std::to_string(lane_id) +
                                                " contains duplicate roadMark sOffset " +
                                                std::to_string(marking_s_offset));
                        continue;
                    }

                    const double roadmark_group_s0 = s0 + roadmark_group.s_offset;

                    if (const pugi::xml_node roadmark_type_node = roadmark_node.child("type"))
                    {
                        const std::string name = roadmark_type_node.attribute("name").as_string("");
                        double line_width_1 = -1.0;
                        if (!parse_optional_finite_double_attribute(
                                roadmark_type_node, "width", -1.0, &line_width_1))
                        {
                            record_structural_error("OpenDRIVE road " + road_id +
                                                    " lane " + std::to_string(lane_id) +
                                                    " contains an invalid roadMark type width");
                            continue;
                        }

                        for (const pugi::xml_node roadmarks_line_node : roadmark_type_node.children("line"))
                        {
                            double line_width_0 = -1.0;
                            double line_length = 0.0;
                            double line_space = 0.0;
                            double line_t_offset = 0.0;
                            double line_s_offset = 0.0;
                            if (!parse_optional_finite_double_attribute(roadmarks_line_node, "width", -1.0, &line_width_0) ||
                                !parse_optional_finite_double_attribute(roadmarks_line_node, "length", 0.0, &line_length) ||
                                !parse_optional_finite_double_attribute(roadmarks_line_node, "space", 0.0, &line_space) ||
                                !parse_optional_finite_double_attribute(roadmarks_line_node, "tOffset", 0.0, &line_t_offset) ||
                                !parse_optional_finite_double_attribute(roadmarks_line_node, "sOffset", 0.0, &line_s_offset) ||
                                line_length < 0.0 || line_space < 0.0 || line_s_offset < 0.0)
                            {
                                record_structural_error("OpenDRIVE road " + road_id +
                                                        " lane " + std::to_string(lane_id) +
                                                        " contains invalid roadMark line numeric data");
                                continue;
                            }
                            const double roadmark_width = line_width_0 < 0 ? line_width_1 : line_width_0;

                            RoadMarksLine roadmarks_line(road_id,
                                                         s0,
                                                         lane_id,
                                                         roadmark_group_s0,
                                                         roadmark_width,
                                                         line_length,
                                                         line_space,
                                                         line_t_offset,
                                                         line_s_offset,
                                                         name,
                                                         roadmarks_line_node.attribute("rule").as_string("none"));
                            roadmarks_line.xml_node = roadmarks_line_node;

                            roadmark_group.roadmark_lines.emplace(std::move(roadmarks_line));
                        }
                    }

                    lane.roadmark_groups.emplace(std::move(roadmark_group));
                }
            }

            /* derive lane borders from lane widths */
            const auto id_lane_iter0 = lanesection.id_to_lane.find(0);
            if (id_lane_iter0 == lanesection.id_to_lane.end())
            {
                log_msg(LogLevel::Error, "road %s laneSection %.9f has no required center lane 0; laneSection discarded", road_id.c_str(), s0);
                road.s_to_lanesection.erase(s0);
                continue;
            }

            /* iterate from id #1 towards +inf */
            const auto id_lane_iter1 = std::next(id_lane_iter0);
            for (auto iter = id_lane_iter1; iter != lanesection.id_to_lane.end(); iter++)
            {
                if (!iter->second.lane_width.empty())
                    iter->second.outer_border = std::prev(iter)->second.outer_border.add(iter->second.lane_width);
                else if (!iter->second.lane_border.empty())
                    iter->second.outer_border = iter->second.lane_border;
                else
                    iter->second.outer_border = std::prev(iter)->second.outer_border;
            }

            /* iterate from id #-1 towards -inf */
            // "For a reverse iterator r constructed from an iterator i, the relationship &*r == &*(i - 1) is always true"
            // The reverse iterator points to the element that is one before the element referred by the id_lane_iter0!
            const std::map<int, Lane>::reverse_iterator r_id_lane_iter1(id_lane_iter0);
            for (auto r_iter = r_id_lane_iter1; r_iter != lanesection.id_to_lane.rend(); r_iter++)
            {
                if (!r_iter->second.lane_width.empty())
                    r_iter->second.outer_border = std::prev(r_iter)->second.outer_border.add(r_iter->second.lane_width.negate());
                else if (!r_iter->second.lane_border.empty())
                    r_iter->second.outer_border = r_iter->second.lane_border;
                else
                    r_iter->second.outer_border = std::prev(r_iter)->second.outer_border;
            }

            // OpenDRIVE® Format Specification, Rev. 1.4, 3.3.2 Lane Offset:
            // "... lane 0 may be offset using a cubic polynom"
            for (auto& id_lane : lanesection.id_to_lane)
            {
                if (id_lane.first == 0 || id_lane.second.lane_border.empty() || !id_lane.second.lane_width.empty())
                    id_lane.second.outer_border = id_lane.second.outer_border.add(road.lane_offset);
            }
        }

        /* parse road objects */
        if (with_road_objects)
        {
            const RoadObjectCorner::Type default_local_outline_type =
                abs_z_for_for_local_road_obj_outline ? RoadObjectCorner::Type_Local_AbsZ : RoadObjectCorner::Type_Local_RelZ;

            for (pugi::xml_node object_node : road_node.child("objects").children("object"))
            {
                const std::string road_object_id = make_unique_id(road.id_to_object, object_node.attribute("id").as_string(""), "road object");
                if (road_object_id.empty())
                {
                    record_structural_error("OpenDRIVE road " + road.id +
                                            " contains an object with an empty or duplicate required id");
                    continue;
                }

                const bool  is_dynamic_object = object_node.attribute("dynamic").as_bool(false);
                RoadObject& road_object = road.id_to_object
                                              .insert({road_object_id,
                                                       RoadObject(road_id,
                                                                  road_object_id,
                                                                  object_node.attribute("s").as_double(0),
                                                                  object_node.attribute("t").as_double(0),
                                                                  object_node.attribute("zOffset").as_double(0),
                                                                  object_node.attribute("length").as_double(0),
                                                                  object_node.attribute("validLength").as_double(0),
                                                                  object_node.attribute("width").as_double(0),
                                                                  object_node.attribute("radius").as_double(0),
                                                                  object_node.attribute("height").as_double(0),
                                                                  object_node.attribute("hdg").as_double(0),
                                                                  object_node.attribute("pitch").as_double(0),
                                                                  object_node.attribute("roll").as_double(0),
                                                                  object_node.attribute("type").as_string(""),
                                                                  object_node.attribute("name").as_string(""),
                                                                  object_node.attribute("orientation").as_string(""),
                                                                  object_node.attribute("subtype").as_string(""),
                                                                  is_dynamic_object)})
                                              .first->second;
                road_object.xml_node = object_node;

                ODR_CHECK_AND_REPAIR(road_object.s0 >= 0, "object::s < 0", road_object.s0 = 0);
                ODR_CHECK_AND_REPAIR(road_object.valid_length >= 0, "object::validLength < 0", road_object.valid_length = 0);
                ODR_CHECK_AND_REPAIR(road_object.length >= 0, "object::length < 0", road_object.length = 0);
                ODR_CHECK_AND_REPAIR(road_object.width >= 0, "object::width < 0", road_object.width = 0);
                ODR_CHECK_AND_REPAIR(road_object.radius >= 0, "object::radius < 0", road_object.radius = 0);
                ODR_CHECK_AND_REPAIR(road_object.height >= 0, "object::height < 0", road_object.height = 0);

                for (pugi::xml_node repeat_node : object_node.children("repeat"))
                {
                    RoadObjectRepeat road_object_repeat(repeat_node.attribute("s").as_double(NAN),
                                                        repeat_node.attribute("length").as_double(0),
                                                        repeat_node.attribute("distance").as_double(0),
                                                        repeat_node.attribute("tStart").as_double(NAN),
                                                        repeat_node.attribute("tEnd").as_double(NAN),
                                                        repeat_node.attribute("widthStart").as_double(NAN),
                                                        repeat_node.attribute("widthEnd").as_double(NAN),
                                                        repeat_node.attribute("heightStart").as_double(NAN),
                                                        repeat_node.attribute("heightEnd").as_double(NAN),
                                                        repeat_node.attribute("zOffsetStart").as_double(NAN),
                                                        repeat_node.attribute("zOffsetEnd").as_double(NAN));
                    road_object_repeat.xml_node = repeat_node;

                    ODR_CHECK_AND_REPAIR(
                        std::isnan(road_object_repeat.s0) || road_object_repeat.s0 >= 0, "object::repeat::s < 0", road_object_repeat.s0 = 0);
                    ODR_CHECK_AND_REPAIR(std::isnan(road_object_repeat.width_start) || road_object_repeat.width_start >= 0,
                                         "object::repeat::widthStart < 0",
                                         road_object_repeat.width_start = 0);
                    ODR_CHECK_AND_REPAIR(std::isnan(road_object_repeat.width_end) || road_object_repeat.width_end >= 0,
                                         "object::repeat::widthStart < 0",
                                         road_object_repeat.width_end = 0);
                    ODR_CHECK_AND_REPAIR(road_object_repeat.length >= 0, "object::repeat::length < 0", road_object_repeat.length = 0);
                    ODR_CHECK_AND_REPAIR(road_object_repeat.distance >= 0, "object::repeat::distance < 0", road_object_repeat.distance = 0);

                    road_object.repeats.push_back(road_object_repeat);
                }

                /* since v1.45 multiple <outline> are allowed and parent tag is <outlines>, not <object>; this supports v1.4 and v1.45+ */
                const pugi::xml_node outlines_parent_node = object_node.child("outlines") ? object_node.child("outlines") : object_node;
                for (const pugi::xml_node outline_node : outlines_parent_node.children("outline"))
                {
                    RoadObjectOutline road_object_outline(outline_node.attribute("id").as_int(-1),
                                                          outline_node.attribute("fillType").as_string(""),
                                                          outline_node.attribute("laneType").as_string(""),
                                                          outline_node.attribute("outer").as_bool(true),
                                                          outline_node.attribute("closed").as_bool(true));
                    road_object_outline.xml_node = outline_node;

                    for (const pugi::xml_node corner_local_node : outline_node.children("cornerLocal"))
                    {
                        const Vec3D pt_local{corner_local_node.attribute("u").as_double(0),
                                             corner_local_node.attribute("v").as_double(0),
                                             corner_local_node.attribute("z").as_double(0)};

                        RoadObjectCorner road_object_corner_local(corner_local_node.attribute("id").as_int(-1),
                                                                  pt_local,
                                                                  corner_local_node.attribute("height").as_double(0),
                                                                  default_local_outline_type);
                        road_object_corner_local.xml_node = corner_local_node;
                        road_object_outline.outline.push_back(road_object_corner_local);
                    }

                    for (const pugi::xml_node corner_road_node : outline_node.children("cornerRoad"))
                    {
                        const Vec3D pt_road{corner_road_node.attribute("s").as_double(0),
                                            corner_road_node.attribute("t").as_double(0),
                                            corner_road_node.attribute("dz").as_double(0)};

                        RoadObjectCorner road_object_corner_road(corner_road_node.attribute("id").as_int(-1),
                                                                 pt_road,
                                                                 corner_road_node.attribute("height").as_double(0),
                                                                 RoadObjectCorner::Type_Road);
                        road_object_corner_road.xml_node = corner_road_node;
                        road_object_outline.outline.push_back(road_object_corner_road);
                    }

                    road_object.outlines.push_back(road_object_outline);
                }

                road_object.lane_validities = extract_lane_validity_records(object_node);
            }
        }
        /* parse signals */
        if (with_road_signals)
        {
            for (const pugi::xml_node signal_node : road_node.child("signals").children("signal"))
            {
                const std::string road_signal_id = make_unique_id(road.id_to_signal, signal_node.attribute("id").as_string(""), "road signal");
                if (road_signal_id.empty())
                {
                    record_structural_error("OpenDRIVE road " + road.id +
                                            " contains a signal with an empty or duplicate required id");
                    continue;
                }

                RoadSignal& road_signal = road.id_to_signal
                                              .insert({road_signal_id,
                                                       RoadSignal(road_id,
                                                                  road_signal_id,
                                                                  signal_node.attribute("name").as_string(""),
                                                                  signal_node.attribute("s").as_double(0),
                                                                  signal_node.attribute("t").as_double(0),
                                                                  signal_node.attribute("dynamic").as_bool(),
                                                                  signal_node.attribute("zOffset").as_double(0),
                                                                  signal_node.attribute("value").as_double(0),
                                                                  signal_node.attribute("height").as_double(0),
                                                                  signal_node.attribute("width").as_double(0),
                                                                  signal_node.attribute("hOffset").as_double(0),
                                                                  signal_node.attribute("pitch").as_double(0),
                                                                  signal_node.attribute("roll").as_double(0),
                                                                  signal_node.attribute("orientation").as_string("none"),
                                                                  signal_node.attribute("country").as_string(""),
                                                                  signal_node.attribute("type").as_string("none"),
                                                                  signal_node.attribute("subtype").as_string("none"),
                                                                  signal_node.attribute("unit").as_string(""),
                                                                  signal_node.attribute("text").as_string("none"))})
                                              .first->second;
                road_signal.xml_node = signal_node;

                for (const auto& numeric : {
                         std::pair<const char*, double*>{"s", &road_signal.s0},
                         {"t", &road_signal.t0},
                         {"zOffset", &road_signal.zOffset},
                         {"value", &road_signal.value},
                         {"height", &road_signal.height},
                         {"width", &road_signal.width},
                         {"hOffset", &road_signal.hOffset},
                         {"pitch", &road_signal.pitch},
                         {"roll", &road_signal.roll}})
                {
                    if (!parse_optional_finite_double_attribute(
                            signal_node, numeric.first,
                            0.0, numeric.second))
                    {
                        record_structural_error("OpenDRIVE road " + road.id +
                                                " signal " + road_signal.id +
                                                " contains invalid numeric attribute '" +
                                                numeric.first + "'");
                    }
                }
                if (road_signal.s0 < 0.0 || road_signal.height < 0.0 ||
                    road_signal.width < 0.0)
                    record_structural_error("OpenDRIVE road " + road.id +
                                            " signal " + road_signal.id +
                                            " has a negative extent or position");

                road_signal.lane_validities = extract_lane_validity_records(signal_node);
            }
        }
    }

    const auto validate_road_link_target = [&](const Road& road,
                                               const RoadLink& link,
                                               const char* relation) {
        if (link.type == RoadLink::Type_None)
            return;

        if (link.type == RoadLink::Type_Road)
        {
            if (id_to_road.find(link.id) == id_to_road.end())
                record_structural_error("OpenDRIVE road " + road.id + " " +
                                        relation + " references missing road '" +
                                        link.id + "'");
            return;
        }

        if (link.type == RoadLink::Type_Junction &&
            id_to_junction.find(link.id) == id_to_junction.end())
            record_structural_error("OpenDRIVE road " + road.id + " " +
                                    relation + " references missing junction '" +
                                    link.id + "'");
    };

    // Resolve topology references only after all roads and junctions have been
    // parsed, because OpenDRIVE does not require targets to precede users in
    // document order.  The literal "-1" is the required no-junction sentinel.
    for (const auto& road_entry : id_to_road)
    {
        const Road& road = road_entry.second;
        validate_road_link_target(road, road.predecessor, "predecessor");
        validate_road_link_target(road, road.successor, "successor");

        if (road.junction.empty())
            record_structural_error("OpenDRIVE road " + road.id +
                                    " has a missing required junction attribute");
        else if (road.junction != "-1" &&
                 id_to_junction.find(road.junction) == id_to_junction.end())
            record_structural_error("OpenDRIVE road " + road.id +
                                    " belongs to missing junction '" +
                                    road.junction + "'");
    }

    for (const auto& junction_entry : id_to_junction)
    {
        const Junction& junction = junction_entry.second;
        const std::string junction_type =
            junction.xml_node.attribute("type").as_string("default");
        for (const auto& connection_entry : junction.id_to_connection)
        {
            const JunctionConnection& connection = connection_entry.second;
            // A virtual junction may use -1 when it has no incoming road.
            if (connection.incoming_road.empty())
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " connection " + connection.id +
                                        " has a missing incomingRoad");
            else if (connection.incoming_road != "-1" &&
                     id_to_road.find(connection.incoming_road) == id_to_road.end())
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " connection " + connection.id +
                                        " incomingRoad references missing road '" +
                                        connection.incoming_road + "'");

            // Direct junctions use linkedRoad instead of connectingRoad.  The
            // legacy JunctionConnection model does not expose linkedRoad, so do
            // not reject that legal form merely because connectingRoad is empty.
            if (connection.connecting_road.empty())
            {
                if (junction_type != "direct")
                    record_structural_error("OpenDRIVE junction " + junction.id +
                                            " connection " + connection.id +
                                            " has a missing connectingRoad");
            }
            else if (id_to_road.find(connection.connecting_road) == id_to_road.end())
                record_structural_error("OpenDRIVE junction " + junction.id +
                                        " connection " + connection.id +
                                        " connectingRoad references missing road '" +
                                        connection.connecting_road + "'");
        }
    }

    std::string topology_error;
    if (!validate_lane_references(id_to_road, id_to_junction,
                                  &topology_error))
        record_structural_error(topology_error);

    for (const auto& road_entry : id_to_road)
    {
        std::string semantic_error;
        try
        {
            if (validate_basic_road_semantics(road_entry.second,
                                              &semantic_error))
                continue;
        }
        catch (const std::exception& exception)
        {
            semantic_error = "OpenDRIVE road " + road_entry.first +
                             " semantic validation failed: " +
                             exception.what();
        }
        valid_ = false;
        if (parse_error_.empty())
            parse_error_ = semantic_error;
        log_msg(LogLevel::Error, "%s", semantic_error.c_str());
    }
}

Road OpenDriveMap::get_road(const std::string& id) const { return this->id_to_road.at(id); }

Junction OpenDriveMap::get_junction(const std::string& id) const { return this->id_to_junction.at(id); }

std::vector<Road> OpenDriveMap::get_roads() const { return get_map_values(this->id_to_road); }

std::vector<Junction> OpenDriveMap::get_junctions() const { return get_map_values(this->id_to_junction); }

bool OpenDriveMap::is_valid() const noexcept { return this->valid_; }

const std::string& OpenDriveMap::get_parse_error() const noexcept { return this->parse_error_; }

RoadNetworkMesh OpenDriveMap::get_road_network_mesh(const double eps) const
{
    RoadNetworkMesh  out_mesh;
    LanesMesh&       lanes_mesh = out_mesh.lanes_mesh;
    RoadmarksMesh&   roadmarks_mesh = out_mesh.roadmarks_mesh;
    RoadObjectsMesh& road_objects_mesh = out_mesh.road_objects_mesh;
    RoadSignalsMesh& road_signals_mesh = out_mesh.road_signals_mesh;

    for (const auto& id_road : this->id_to_road)
    {
        const Road& road = id_road.second;
        lanes_mesh.road_start_indices[lanes_mesh.vertices.size()] = road.id;
        roadmarks_mesh.road_start_indices[roadmarks_mesh.vertices.size()] = road.id;
        road_objects_mesh.road_start_indices[road_objects_mesh.vertices.size()] = road.id;
        road_signals_mesh.road_start_indices[road_signals_mesh.vertices.size()] = road.id;

        for (const auto& s_lanesec : road.s_to_lanesection)
        {
            const LaneSection& lanesec = s_lanesec.second;
            lanes_mesh.lanesec_start_indices[lanes_mesh.vertices.size()] = lanesec.s0;
            roadmarks_mesh.lanesec_start_indices[roadmarks_mesh.vertices.size()] = lanesec.s0;
            for (const auto& id_lane : lanesec.id_to_lane)
            {
                const Lane&       lane = id_lane.second;
                const std::size_t lanes_idx_offset = lanes_mesh.vertices.size();
                lanes_mesh.lane_start_indices[lanes_idx_offset] = lane.id;
                lanes_mesh.add_mesh(road.get_lane_mesh(lane, eps));

                std::size_t roadmarks_idx_offset = roadmarks_mesh.vertices.size();
                roadmarks_mesh.lane_start_indices[roadmarks_idx_offset] = lane.id;
                const std::vector<RoadMark> roadmarks = lane.get_roadmarks(lanesec.s0, road.get_lanesection_end(lanesec));
                for (const RoadMark& roadmark : roadmarks)
                {
                    roadmarks_idx_offset = roadmarks_mesh.vertices.size();
                    roadmarks_mesh.roadmark_type_start_indices[roadmarks_idx_offset] = roadmark.type;
                    roadmarks_mesh.add_mesh(road.get_roadmark_mesh(lane, roadmark, eps));
                }
            }
        }

        for (const auto& id_road_object : road.id_to_object)
        {
            const RoadObject& road_object = id_road_object.second;
            const std::size_t road_objs_idx_offset = road_objects_mesh.vertices.size();
            road_objects_mesh.road_object_start_indices[road_objs_idx_offset] = road_object.id;
            road_objects_mesh.add_mesh(road.get_road_object_mesh(road_object, eps));
        }

        for (const auto& id_signal : road.id_to_signal)
        {
            const RoadSignal& road_signal = id_signal.second;
            const std::size_t signals_idx_offset = road_signals_mesh.vertices.size();
            road_signals_mesh.road_signal_start_indices[signals_idx_offset] = road_signal.id;
            road_signals_mesh.add_mesh(road.get_road_signal_mesh(road_signal));
        }
    }

    return out_mesh;
}

RoutingGraph OpenDriveMap::get_routing_graph() const
{
    RoutingGraph routing_graph;
    if (!this->is_valid())
        return routing_graph;

    // OpenDRIVE lane predecessor/successor declarations describe connections
    // at the start/end of a lane section in reference-line direction; they are
    // explicitly independent of driving direction.  Turn those physical links
    // into directed routing edges using the road rule and lane sign.
    const auto lane_allows_direction = [](const Road& road, const Lane& lane, const bool increasing_s) {
        if (lane.id == 0)
            return false;
        const bool traversable = lane.type == "driving" || lane.type == "entry" ||
                                 lane.type == "exit" || lane.type == "onRamp" ||
                                 lane.type == "offRamp" || lane.type == "connectingRamp" ||
                                 lane.type == "bidirectional";
        if (!traversable)
            return false;
        if (lane.type == "bidirectional")
            return true;
        const bool nominal_increasing_s = road.left_hand_traffic ? lane.id > 0 : lane.id < 0;
        return nominal_increasing_s == increasing_s;
    };

    const LaneTopology topology = BuildLaneTopology(id_to_road, id_to_junction);
    for (const bool source_at_begin : {false, true})
    {
        const LaneConnections& connections = source_at_begin
            ? topology.begin_connections : topology.end_connections;
        for (const auto& source_entry : connections)
        {
            const LaneKey& source_key = source_entry.first;
            const auto source_road = id_to_road.find(source_key.road_id);
            if (source_road == id_to_road.end())
                continue;
            const auto source_section =
                source_road->second.s_to_lanesection.find(source_key.lanesection_s0);
            if (source_section == source_road->second.s_to_lanesection.end())
                continue;
            const auto source_lane =
                source_section->second.id_to_lane.find(source_key.lane_id);
            if (source_lane == source_section->second.id_to_lane.end() ||
                !lane_allows_direction(source_road->second, source_lane->second,
                                       !source_at_begin))
                continue;
            for (const LaneConnectionTarget& target : source_entry.second)
            {
                const auto target_road = id_to_road.find(target.lane.road_id);
                if (target_road == id_to_road.end())
                    continue;
                const auto target_section = target_road->second.s_to_lanesection.find(
                    target.lane.lanesection_s0);
                if (target_section == target_road->second.s_to_lanesection.end())
                    continue;
                const auto target_lane =
                    target_section->second.id_to_lane.find(target.lane.lane_id);
                if (target_lane == target_section->second.id_to_lane.end() ||
                    !lane_allows_direction(target_road->second, target_lane->second,
                                           target.at_begin))
                    continue;
                const double weight = source_road->second.get_lanesection_length(
                    source_section->second);
                if (!std::isfinite(weight) || weight < 0.0)
                    continue;
                routing_graph.add_edge(RoutingGraphEdge(source_key, target.lane,
                                                        weight));
            }
        }
    }

    return routing_graph;
}

} // namespace odr
