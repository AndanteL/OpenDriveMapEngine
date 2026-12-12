#include "FindRoute.h"
#include "OpenDriveMap.h"

#include "TestSupport.h"
#include <initializer_list>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace
{
Point point_on_road(const odr::OpenDriveMap& map, const std::string& road_id, const double s, const double t)
{
    const odr::Vec3D xyz = map.get_road(road_id).get_xyz(s, t, 0.0);
    return {xyz[0], xyz[1], xyz[2]};
}

void verify(const std::string& filename,
            const std::string& start_road,
            const double start_s,
            const double start_t,
            const std::string& goal_road,
            const double goal_s,
            const double goal_t,
            const std::initializer_list<int> expected)
{
    const odr::OpenDriveMap map(filename);
    const Point start = point_on_road(map, start_road, start_s, start_t);
    const Point goal = point_on_road(map, goal_road, goal_s, goal_t);
    const std::map<int, int> route = FindRoute(filename, start.x, start.y, goal.x, goal.y);
    std::vector<int> actual;
    for (const auto& index_road : route)
        actual.push_back(index_road.second);
    if (actual != std::vector<int>(expected))
    {
        std::cerr << filename << " route mismatch; actual:";
        for (const int road : actual)
            std::cerr << ' ' << road;
        std::cerr << '\n';
        REQUIRE(false);
    }
}
} // namespace

int main(int argc, char** argv)
{
    REQUIRE(argc == 2);
    const std::string root = argv[1];

    verify(root + "/SHIZI.xodr", "1", 100.0, -1.875, "3", 100.0, -1.875, {1, 10, 2, 58, 3});
    verify(root + "/SHIZI.xodr", "3", 100.0, 1.875, "1", 100.0, 1.875, {3, 82, 2, 37, 1});
    verify(root + "/1126.xodr", "4", 60.0, -2.25, "381", 20.0, -2.25, {4, 426, 5, 481, 381});
    verify(root + "/xingche1.xodr", "3", 50.0, -2.25, "4", 100.0, -2.25, {3, 55, 4});
    verify(root + "/1111.xodr", "1", 50.0, -1.875, "1", 500.0, -1.875, {1});
    verify(root + "/1111.xodr", "1", 500.0, 1.875, "1", 50.0, 1.875, {1});

    std::cout << "routing_xodr_smoke_test: OK\n";
    return 0;
}
