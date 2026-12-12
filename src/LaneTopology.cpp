#include "LaneTopology.h"

#include <cmath>
#include <functional>

namespace odr
{

LaneConnectionTarget::LaneConnectionTarget(LaneKey lane_value,
                                           const bool at_begin_value) :
    lane(std::move(lane_value)), at_begin(at_begin_value)
{
}

bool HasPositiveLaneWidthAtEndpoint(const Road& road,
                                    const LaneSection& section,
                                    const Lane& lane,
                                    const bool at_begin)
{
    if (lane.id == 0)
        return false;
    const auto inner = section.id_to_lane.find(next_towards_zero(lane.id));
    if (inner == section.id_to_lane.end())
        return false;
    const double s = at_begin ? section.s0 : road.get_lanesection_end(section);
    const double width =
        std::abs(lane.outer_border.get(s) - inner->second.outer_border.get(s));
    return std::isfinite(width) && width > 1e-9;
}

namespace
{

void AddConnection(const LaneKey& first,
                   const bool first_at_begin,
                   const LaneKey& second,
                   const bool second_at_begin,
                   LaneTopology* topology)
{
    LaneConnections& first_connections =
        first_at_begin ? topology->begin_connections : topology->end_connections;
    LaneConnections& second_connections =
        second_at_begin ? topology->begin_connections : topology->end_connections;
    first_connections[first].emplace(second, second_at_begin);
    second_connections[second].emplace(first, first_at_begin);
}

void AddPositiveWidthConnection(const Road& first_road,
                                const LaneSection& first_section,
                                const Lane& first_lane,
                                const bool first_at_begin,
                                const Road& second_road,
                                const LaneSection& second_section,
                                const Lane& second_lane,
                                const bool second_at_begin,
                                LaneTopology* topology)
{
    if (!HasPositiveLaneWidthAtEndpoint(first_road, first_section, first_lane,
                                        first_at_begin) ||
        !HasPositiveLaneWidthAtEndpoint(second_road, second_section,
                                        second_lane, second_at_begin))
        return;
    AddConnection(first_lane.key, first_at_begin, second_lane.key,
                  second_at_begin, topology);
}

} // namespace

LaneTopology BuildLaneTopology(
    const std::map<std::string, Road>& roads,
    const std::map<std::string, Junction>& junctions)
{
    LaneTopology topology;

    // LaneSection boundaries use the explicit neighboring section, never an
    // arbitrary same-id lane elsewhere in the road.
    for (const auto& road_entry : roads)
    {
        const Road& road = road_entry.second;
        for (auto section = road.s_to_lanesection.begin();
             section != road.s_to_lanesection.end(); ++section)
        {
            const auto next = std::next(section);
            if (next == road.s_to_lanesection.end())
                break;
            for (const auto& lane_entry : section->second.id_to_lane)
            {
                const Lane& lane = lane_entry.second;
                const auto target =
                    next->second.id_to_lane.find(
                        lane.xml_node.child("link").child("successor")
                            ? lane.successor : lane.id);
                if (lane.id != 0 && target != next->second.id_to_lane.end() &&
                    target->second.id != 0 &&
                    [&] {
                        const pugi::xml_node reciprocal =
                            target->second.xml_node.child("link").child("predecessor");
                        return !reciprocal || target->second.predecessor == lane.id;
                    }())
                    AddPositiveWidthConnection(
                        road, section->second, lane, false, road, next->second,
                        target->second, true, &topology);
            }
            for (const auto& lane_entry : next->second.id_to_lane)
            {
                const Lane& lane = lane_entry.second;
                const auto source =
                    section->second.id_to_lane.find(
                        lane.xml_node.child("link").child("predecessor")
                            ? lane.predecessor : lane.id);
                if (lane.id != 0 && source != section->second.id_to_lane.end() &&
                    source->second.id != 0 &&
                    [&] {
                        const pugi::xml_node reciprocal =
                            source->second.xml_node.child("link").child("successor");
                        return !reciprocal || source->second.successor == lane.id;
                    }())
                    AddPositiveWidthConnection(
                        road, section->second, source->second, false, road,
                        next->second, lane, true, &topology);
            }
        }
    }

    // A road link without an explicit lane link connects the same lane id.
    // Zero is the absence sentinel, not a center-lane connection. contactPoint
    // determines whether the target is its first or last laneSection.
    for (const auto& road_entry : roads)
    {
        const Road& road = road_entry.second;
        for (const bool at_begin : {true, false})
        {
            const RoadLink& link = at_begin ? road.predecessor : road.successor;
            if (link.type != RoadLink::Type_Road ||
                link.contact_point == RoadLink::ContactPoint_None)
                continue;
            const auto target_road = roads.find(link.id);
            if (target_road == roads.end() ||
                target_road->second.s_to_lanesection.empty())
                continue;
            const bool target_at_begin =
                link.contact_point == RoadLink::ContactPoint_Start;
            const LaneSection& source_section =
                at_begin ? road.s_to_lanesection.begin()->second
                         : road.s_to_lanesection.rbegin()->second;
            const LaneSection& target_section =
                target_at_begin
                    ? target_road->second.s_to_lanesection.begin()->second
                    : target_road->second.s_to_lanesection.rbegin()->second;
            for (const auto& lane_entry : source_section.id_to_lane)
            {
                const Lane& lane = lane_entry.second;
                const pugi::xml_node declaration = lane.xml_node.child("link").child(
                    at_begin ? "predecessor" : "successor");
                // Missing lane links default to the same lane id. If the
                // opposite endpoint explicitly points elsewhere, do not also
                // manufacture a contradictory same-id connection.
                const int target_id = declaration ? (at_begin ? lane.predecessor
                                                              : lane.successor)
                                                 : lane.id;
                const auto target = target_section.id_to_lane.find(target_id);
                if (lane.id != 0 && target_id != 0 &&
                    target != target_section.id_to_lane.end() &&
                    [&] {
                        const Lane& other = target->second;
                        const pugi::xml_node reciprocal = other.xml_node.child(
                            "link").child(target_at_begin ? "predecessor"
                                                         : "successor");
                        const int reciprocal_id = target_at_begin
                            ? other.predecessor : other.successor;
                        return !reciprocal || reciprocal_id == lane.id;
                    }())
                    AddPositiveWidthConnection(
                        road, source_section, lane, at_begin, target_road->second,
                        target_section, target->second, target_at_begin,
                        &topology);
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
            const bool connecting_at_begin =
                connection.contact_point == JunctionConnection::ContactPoint_Start;
            const LaneSection& connecting_section =
                connecting_at_begin
                    ? connecting->second.s_to_lanesection.begin()->second
                    : connecting->second.s_to_lanesection.rbegin()->second;
            for (const bool incoming_at_begin : {true, false})
            {
                const RoadLink& junction_link = incoming_at_begin
                    ? incoming->second.predecessor : incoming->second.successor;
                if (junction_link.type != RoadLink::Type_Junction ||
                    junction_link.id != junction.id)
                    continue;
                const LaneSection& incoming_section =
                    incoming_at_begin
                        ? incoming->second.s_to_lanesection.begin()->second
                        : incoming->second.s_to_lanesection.rbegin()->second;
                for (const JunctionLaneLink& lane_link : connection.lane_links)
                {
                    const auto from = incoming_section.id_to_lane.find(lane_link.from);
                    const auto to = connecting_section.id_to_lane.find(lane_link.to);
                    if (lane_link.from != 0 && lane_link.to != 0 &&
                        from != incoming_section.id_to_lane.end() &&
                        to != connecting_section.id_to_lane.end())
                        AddPositiveWidthConnection(
                            incoming->second, incoming_section, from->second,
                            incoming_at_begin, connecting->second,
                            connecting_section, to->second, connecting_at_begin,
                            &topology);
                }
            }
        }
    }
    return topology;
}

} // namespace odr
