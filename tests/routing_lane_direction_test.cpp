#include "OpenDriveMap.h"

#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
void Require(const bool condition, const std::string& message)
{
    if (!condition)
        throw std::runtime_error(message);
}

bool Same(const odr::LaneKey& lhs, const odr::LaneKey& rhs)
{
    return std::equal_to<odr::LaneKey>{}(lhs, rhs);
}

bool Contains(const std::vector<odr::LaneKey>& lanes, const odr::LaneKey& expected)
{
    for (const odr::LaneKey& lane : lanes)
        if (Same(lane, expected))
            return true;
    return false;
}

void RequireEdge(const odr::RoutingGraph& graph, const odr::LaneKey& from, const odr::LaneKey& to)
{
    Require(Contains(graph.get_lane_successors(from), to), "missing directed lane edge " + from.to_string() + " -> " + to.to_string());
}

void RequireNoEdge(const odr::RoutingGraph& graph, const odr::LaneKey& from, const odr::LaneKey& to)
{
    Require(!Contains(graph.get_lane_successors(from), to), "illegal reverse lane edge " + from.to_string() + " -> " + to.to_string());
}
} // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "expected the directional OpenDRIVE fixture path");
        const odr::OpenDriveMap map(argv[1]);
        Require(map.is_valid(), "directional fixture failed to parse: " + map.get_parse_error());
        const odr::RoutingGraph graph = map.get_routing_graph();

        const odr::LaneKey a0_neg("rht-a", 0.0, -1);
        const odr::LaneKey a5_neg("rht-a", 5.0, -1);
        const odr::LaneKey b0_neg("rht-b", 0.0, -1);
        RequireEdge(graph, a0_neg, a5_neg);
        RequireEdge(graph, a5_neg, b0_neg);
        RequireNoEdge(graph, a5_neg, a0_neg);
        RequireNoEdge(graph, b0_neg, a5_neg);

        const odr::LaneKey a0_pos("rht-a", 0.0, 1);
        const odr::LaneKey a5_pos("rht-a", 5.0, 1);
        const odr::LaneKey b0_pos("rht-b", 0.0, 1);
        RequireEdge(graph, b0_pos, a5_pos);
        RequireEdge(graph, a5_pos, a0_pos);
        RequireNoEdge(graph, a0_pos, a5_pos);
        RequireNoEdge(graph, a5_pos, b0_pos);

        const odr::LaneKey c_pos("lht-c", 0.0, 1);
        const odr::LaneKey d_pos("lht-d", 0.0, 1);
        const odr::LaneKey c_neg("lht-c", 0.0, -1);
        const odr::LaneKey d_neg("lht-d", 0.0, -1);
        RequireEdge(graph, c_pos, d_pos);
        RequireEdge(graph, d_neg, c_neg);
        RequireNoEdge(graph, d_pos, c_pos);
        RequireNoEdge(graph, c_neg, d_neg);

        std::cout << "routing_lane_direction_test: PASS\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "routing_lane_direction_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}
