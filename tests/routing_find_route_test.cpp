#include "FindRoute.h"
#include "OpenDriveMap.h"

#include "TestSupport.h"
#include <cmath>
#include <initializer_list>
#include <iostream>
#include <map>
#include <string>
#include <utility>
#include <vector>

struct PackLeakProbe
{
    char marker;
    double value;
};

static_assert(sizeof(STCoordinate) == sizeof(int) + 2 * sizeof(double), "STCoordinate wire layout changed");
static_assert(alignof(PackLeakProbe) > 1, "FindRoute.h leaked one-byte packing into its includer");

namespace
{
std::vector<int> values(const std::map<int, int>& route)
{
    std::vector<int> result;
    for (const auto& index_road : route)
        result.push_back(index_road.second);
    return result;
}

void expect_route(const std::map<int, int>& route, const std::initializer_list<int> expected)
{
    const std::vector<int> actual = values(route);
    if (actual != std::vector<int>(expected))
    {
        std::cerr << "route mismatch; actual:";
        for (const int road : actual)
            std::cerr << ' ' << road;
        std::cerr << '\n';
        REQUIRE(false);
    }
}

void expect_detailed_route(
    const std::vector<RouteRoad>& route,
    const std::initializer_list<std::pair<const char*, bool>> expected)
{
    REQUIRE(route.size() == expected.size());
    std::size_t index = 0;
    for (const auto& traversal : expected)
    {
        REQUIRE(route[index].road_id == traversal.first);
        REQUIRE(route[index].increasing_s == traversal.second);
        ++index;
    }
}

Point point_on_road(const odr::OpenDriveMap& map, const std::string& road_id, const double s, const double t)
{
    const odr::Vec3D xyz = map.get_road(road_id).get_xyz(s, t, 0.0);
    return {xyz[0], xyz[1], xyz[2]};
}
} // namespace

int main(int argc, char** argv)
{
    REQUIRE(argc == 3);
    const std::string filename = argv[1];
    const odr::OpenDriveMap map(filename);

    const Point road1_forward = point_on_road(map, "1", 100.0, -1.75);
    const Point road2_forward = point_on_road(map, "2", 50.0, -1.75);
    expect_route(FindRoute(filename, road1_forward.x, road1_forward.y, road2_forward.x, road2_forward.y), {1, 6, 2});
    STCoordinate matched_start;
    STCoordinate matched_goal;
    const std::vector<RouteRoad> forward_detail = FindRouteDetailed(
        filename, road1_forward.x, road1_forward.y, road2_forward.x, road2_forward.y, &matched_start, &matched_goal);
    REQUIRE(forward_detail.size() == 3);
    REQUIRE(forward_detail[0].road_id == "1" && forward_detail[0].increasing_s);
    REQUIRE(forward_detail[1].road_id == "6" && forward_detail[1].increasing_s);
    REQUIRE(forward_detail[2].road_id == "2" && forward_detail[2].increasing_s);
    REQUIRE(matched_start.id == 1 && std::abs(matched_start.s - 100.0) < 0.05);
    REQUIRE(matched_goal.id == 2 && std::abs(matched_goal.s - 50.0) < 0.05);
    REQUIRE(startST_global.id == 1 && goalST_global.id == 2); // legacy wrapper remains compatible

    const Point road2_backward = point_on_road(map, "2", 50.0, 1.75);
    const Point road1_backward = point_on_road(map, "1", 100.0, 1.75);
    expect_route(FindRoute(filename, road2_backward.x, road2_backward.y, road1_backward.x, road1_backward.y), {2, 12, 1});
    const std::vector<RouteRoad> backward_detail =
        FindRouteDetailed(filename, road2_backward.x, road2_backward.y, road1_backward.x, road1_backward.y);
    REQUIRE(backward_detail.size() == 3);
    REQUIRE(backward_detail[0].road_id == "2" && !backward_detail[0].increasing_s);
    REQUIRE(backward_detail[1].road_id == "12" && backward_detail[1].increasing_s);
    REQUIRE(backward_detail[2].road_id == "1" && !backward_detail[2].increasing_s);

    // The positive lane on road 1 travels toward decreasing s and has no
    // predecessor; it cannot legally reach road 2 through this junction.
    REQUIRE(FindRoute(filename, road1_backward.x, road1_backward.y, road2_forward.x, road2_forward.y).empty());

    const Point same_road_goal = point_on_road(map, "1", 200.0, -1.75);
    expect_route(FindRoute(filename, road1_forward.x, road1_forward.y, same_road_goal.x, same_road_goal.y), {1});

    REQUIRE(FindRouteDetailed(filename, 1.0e9, 1.0e9,
                             road2_forward.x, road2_forward.y).empty());

    const std::string disconnected_filename = argv[2];
    const odr::OpenDriveMap disconnected(disconnected_filename);
    REQUIRE(disconnected.is_valid());
    const Point disconnected_start =
        point_on_road(disconnected, "20", 1.0, -1.75);
    const Point disconnected_goal =
        point_on_road(disconnected, "20", 29.0, -1.75);
    REQUIRE(FindRouteDetailed(disconnected_filename,
                             disconnected_start.x, disconnected_start.y,
                             disconnected_goal.x, disconnected_goal.y).empty());

    // The same three-section chain remains routeable when each target section
    // explicitly points back to the source lane.
    const Point section_start =
        point_on_road(disconnected, "21", 1.0, -1.75);
    const Point section_goal =
        point_on_road(disconnected, "21", 29.0, -1.75);
    expect_detailed_route(
        FindRouteDetailed(disconnected_filename,
                          section_start.x, section_start.y,
                          section_goal.x, section_goal.y),
        {{"21", true}});

    // A direct road edge requires both the source lane mapping and any
    // explicitly declared reciprocal link at the target boundary to agree.
    const Point direct_ok_start =
        point_on_road(disconnected, "30", 1.0, -1.75);
    const Point direct_ok_goal =
        point_on_road(disconnected, "31", 9.0, -1.75);
    expect_detailed_route(
        FindRouteDetailed(disconnected_filename,
                          direct_ok_start.x, direct_ok_start.y,
                          direct_ok_goal.x, direct_ok_goal.y),
        {{"30", true}, {"31", true}});

    const Point direct_bad_start =
        point_on_road(disconnected, "40", 1.0, -1.75);
    const Point direct_bad_goal =
        point_on_road(disconnected, "41", 9.0, -1.75);
    REQUIRE(FindRouteDetailed(disconnected_filename,
                             direct_bad_start.x, direct_bad_start.y,
                             direct_bad_goal.x, direct_bad_goal.y).empty());

    // The junction cases use contactPoint=end and opposite lane signs. This
    // proves that the target successor (not predecessor) is compared with the
    // laneLink source id (not its target id).
    const Point junction_ok_start =
        point_on_road(disconnected, "50", 1.0, -1.75);
    const Point junction_ok_goal =
        point_on_road(disconnected, "51", 1.0, 1.75);
    expect_detailed_route(
        FindRouteDetailed(disconnected_filename,
                          junction_ok_start.x, junction_ok_start.y,
                          junction_ok_goal.x, junction_ok_goal.y),
        {{"50", true}, {"51", false}});

    const Point junction_bad_start =
        point_on_road(disconnected, "60", 1.0, -1.75);
    const Point junction_bad_goal =
        point_on_road(disconnected, "61", 1.0, 1.75);
    REQUIRE(FindRouteDetailed(disconnected_filename,
                             junction_bad_start.x, junction_bad_start.y,
                             junction_bad_goal.x, junction_bad_goal.y).empty());

    std::cout << "routing_find_route_test: OK\n";
    return 0;
}
