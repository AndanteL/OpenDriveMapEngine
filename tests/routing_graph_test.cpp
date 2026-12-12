#include "RoutingGraph.h"

#include "TestSupport.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
bool same_lane(const odr::LaneKey& lhs, const odr::LaneKey& rhs)
{
    return std::equal_to<odr::LaneKey>{}(lhs, rhs);
}

void assert_path(const std::vector<odr::LaneKey>& actual, const std::vector<odr::LaneKey>& expected)
{
    REQUIRE(actual.size() == expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i)
        REQUIRE(same_lane(actual[i], expected[i]));
}
} // namespace

int main()
{
    const odr::LaneKey a("a", 0.0, -1);
    const odr::LaneKey b("b", 0.0, -1);
    const odr::LaneKey c("c", 0.0, -1);
    const odr::LaneKey d("d", 0.0, -1);
    const odr::LaneKey isolated("isolated", 0.0, -1);

    odr::RoutingGraph graph;
    graph.add_edge({a, b, 10.0});
    graph.add_edge({a, c, 1.0});
    graph.add_edge({c, b, 1.0});
    graph.add_edge({b, d, 1.0});

    // Regression: a later relaxation must also replace the predecessor.
    assert_path(graph.shortest_path(a, d), {a, c, b, d});
    REQUIRE(graph.shortest_path(d, a).empty());
    assert_path(graph.shortest_path(isolated, isolated), {isolated});

    // Duplicate topology declarations retain only their cheapest weight.
    graph.add_edge({a, b, 0.5});
    assert_path(graph.shortest_path(a, d), {a, b, d});
    const auto successors = graph.get_lane_successors(a);
    REQUIRE(successors.size() == 2);

    bool rejected = false;
    try
    {
        graph.add_edge({a, d, -1.0});
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }
    REQUIRE(rejected);

    rejected = false;
    try
    {
        graph.add_edge({a, d, std::numeric_limits<double>::quiet_NaN()});
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }
    REQUIRE(rejected);

    std::cout << "routing_graph_test: OK\n";
    return 0;
}
