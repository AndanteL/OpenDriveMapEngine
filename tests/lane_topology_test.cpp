#include "LaneTopology.h"
#include "OpenDriveMap.h"

#include "TestSupport.h"
#include <iostream>
#include <string>

namespace
{

bool SameLane(const odr::LaneKey& lhs, const odr::LaneKey& rhs)
{
    return std::equal_to<odr::LaneKey>{}(lhs, rhs);
}

void RequireConnection(const odr::LaneConnections& connections,
                       const odr::LaneKey& source,
                       const odr::LaneKey& target,
                       const bool target_at_begin)
{
    const auto found = connections.find(source);
    if (found == connections.end())
    {
        std::cerr << "missing source " << source.to_string() << '\n';
        for (const auto& entry : connections)
        {
            std::cerr << "source " << entry.first.to_string() << ':';
            for (const auto& target : entry.second)
                std::cerr << ' ' << target.lane.to_string()
                          << (target.at_begin ? " begin" : " end");
            std::cerr << '\n';
        }
    }
    REQUIRE(found != connections.end());
    bool matched = false;
    for (const odr::LaneConnectionTarget& relation : found->second)
        matched = matched || (SameLane(relation.lane, target) &&
                              relation.at_begin == target_at_begin);
    if (found != connections.end() && !matched)
    {
        std::cerr << "wrong target for " << source.to_string() << '\n';
        for (const auto& target : found->second)
            std::cerr << "actual " << target.lane.to_string()
                      << (target.at_begin ? " begin" : " end") << '\n';
    }
    REQUIRE(matched);
}

void VerifyLaneSectionConnections()
{
    odr::Road road("sections", 20.0, "-1", "", false);
    road.s_to_lanesection.emplace(0.0, odr::LaneSection("sections", 0.0));
    road.s_to_lanesection.emplace(10.0, odr::LaneSection("sections", 10.0));
    for (auto& section_entry : road.s_to_lanesection)
    {
        odr::LaneSection& section = section_entry.second;
        section.id_to_lane.emplace(0, odr::Lane("sections", section.s0, 0, false, "none"));
        section.id_to_lane.emplace(-1, odr::Lane("sections", section.s0, -1, false, "driving"));
        section.id_to_lane.at(0).outer_border.s0_to_poly[section.s0] =
            odr::Poly3(section.s0, 0.0, 0.0, 0.0, 0.0);
        section.id_to_lane.at(-1).outer_border.s0_to_poly[section.s0] =
            odr::Poly3(section.s0, -3.0, 0.0, 0.0, 0.0);
    }
    road.s_to_lanesection.at(0.0).id_to_lane.at(-1).successor = -1;
    road.s_to_lanesection.at(10.0).id_to_lane.at(-1).predecessor = -1;

    const odr::LaneTopology topology = odr::BuildLaneTopology({{"sections", road}}, {});
    const odr::LaneKey first("sections", 0.0, -1);
    const odr::LaneKey second("sections", 10.0, -1);
    RequireConnection(topology.end_connections, first, second, true);
    RequireConnection(topology.begin_connections, second, first, false);

    odr::Road implicit = road;
    for (auto& section : implicit.s_to_lanesection)
        for (auto& lane : section.second.id_to_lane)
            lane.second.xml_node = pugi::xml_node{};
    implicit.s_to_lanesection.at(0.0).id_to_lane.at(-1).successor = 0;
    implicit.s_to_lanesection.at(10.0).id_to_lane.at(-1).predecessor = 0;
    const odr::LaneTopology implicit_topology =
        odr::BuildLaneTopology({{"sections", implicit}}, {});
    RequireConnection(implicit_topology.end_connections, first, second, true);
    RequireConnection(implicit_topology.begin_connections, second, first, false);

    REQUIRE(odr::HasPositiveLaneWidthAtEndpoint(
        road, road.s_to_lanesection.at(0.0),
        road.s_to_lanesection.at(0.0).id_to_lane.at(-1), false));
    REQUIRE(!odr::HasPositiveLaneWidthAtEndpoint(
        road, road.s_to_lanesection.at(0.0),
        road.s_to_lanesection.at(0.0).id_to_lane.at(0), false));
}

void VerifyJunctionConnection()
{
    odr::Road incoming("10", 10.0, "-1", "", false);
    odr::Road connecting("20", 10.0, "30", "", false);
    incoming.successor = odr::RoadLink("30", odr::RoadLink::Type_Junction,
                                       odr::RoadLink::ContactPoint_None);
    for (odr::Road* road : {&incoming, &connecting})
    {
        road->s_to_lanesection.emplace(0.0, odr::LaneSection(road->id, 0.0));
        odr::LaneSection& section = road->s_to_lanesection.at(0.0);
        section.id_to_lane.emplace(0, odr::Lane(road->id, 0.0, 0, false, "none"));
        section.id_to_lane.emplace(-1, odr::Lane(road->id, 0.0, -1, false, "driving"));
        section.id_to_lane.at(0).outer_border.s0_to_poly[0.0] =
            odr::Poly3(0.0, 0.0, 0.0, 0.0, 0.0);
        section.id_to_lane.at(-1).outer_border.s0_to_poly[0.0] =
            odr::Poly3(0.0, -3.0, 0.0, 0.0, 0.0);
    }
    odr::Junction junction("", "30");
    junction.id_to_connection.emplace(
        "0", odr::JunctionConnection("0", "10", "20",
                                     odr::JunctionConnection::ContactPoint_End));
    junction.id_to_connection.at("0").lane_links.emplace(-1, -1);

    const odr::LaneTopology topology = odr::BuildLaneTopology(
        {{"10", incoming}, {"20", connecting}}, {{"30", junction}});
    RequireConnection(topology.end_connections, odr::LaneKey("10", 0.0, -1),
                      odr::LaneKey("20", 0.0, -1), false);
    RequireConnection(topology.end_connections, odr::LaneKey("20", 0.0, -1),
                      odr::LaneKey("10", 0.0, -1), false);
}

} // namespace

int main(int argc, char** argv)
{
    REQUIRE(argc == 2);
    REQUIRE(std::less<odr::JunctionLaneLink>{}(
        odr::JunctionLaneLink(-2, -1), odr::JunctionLaneLink(-1, -1)));
    REQUIRE(std::less<odr::RoadMarkGroup>{}(
        odr::RoadMarkGroup("a", 0.0, -1, 0.1, 0.0, 0.0, "none", "standard", "white", "standard", "both"),
        odr::RoadMarkGroup("b", 0.0, -1, 0.1, 0.0, 0.0, "none", "standard", "white", "standard", "both")));
    const std::string root = argv[1];
    VerifyLaneSectionConnections();
    VerifyJunctionConnection();

    const odr::OpenDriveMap map(root + "/tests/data/topology_contact_end.xodr");
    REQUIRE(map.is_valid());
    const odr::LaneTopology topology =
        odr::BuildLaneTopology(map.id_to_road, map.id_to_junction);
    RequireConnection(topology.end_connections, odr::LaneKey("1", 0.0, -1),
                      odr::LaneKey("2", 0.0, 1), false);
    RequireConnection(topology.end_connections, odr::LaneKey("2", 0.0, -1),
                      odr::LaneKey("1", 0.0, 1), false);
    RequireConnection(topology.end_connections, odr::LaneKey("1", 0.0, 1),
                      odr::LaneKey("2", 0.0, -1), false);
    RequireConnection(topology.end_connections, odr::LaneKey("2", 0.0, 1),
                      odr::LaneKey("1", 0.0, -1), false);

    const odr::RoutingGraph graph = map.get_routing_graph();
    REQUIRE(!graph.shortest_path(odr::LaneKey("1", 0.0, -1),
                                odr::LaneKey("2", 0.0, 1)).empty());
    REQUIRE(!graph.shortest_path(odr::LaneKey("2", 0.0, -1),
                                odr::LaneKey("1", 0.0, 1)).empty());
    REQUIRE(graph.shortest_path(odr::LaneKey("2", 0.0, 1),
                               odr::LaneKey("1", 0.0, -1)).empty());
    REQUIRE(graph.shortest_path(odr::LaneKey("1", 0.0, 1),
                               odr::LaneKey("2", 0.0, -1)).empty());

    std::cout << "lane_topology_test: OK\n";
    return 0;
}
