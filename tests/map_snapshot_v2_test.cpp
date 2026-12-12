#include "FindRoute.h"
#include "Lane.h"
#include "LaneSection.h"
#include "MapSnapshotV2.h"
#include "OpenDriveMap.h"
#include "Road.h"

#include "TestSupport.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

namespace
{

double lane_center_t(const odr::OpenDriveMap& map, const std::string& road_id,
                     const double section_s0, const int lane_id, const double s)
{
    const odr::Road& road = map.id_to_road.at(road_id);
    const odr::LaneSection& section = road.s_to_lanesection.at(section_s0);
    const double outer = section.id_to_lane.at(lane_id).outer_border.get(s);
    const int inner_id = lane_id > 0 ? lane_id - 1 : lane_id + 1;
    const double inner = section.id_to_lane.at(inner_id).outer_border.get(s);
    return 0.5 * (outer + inner);
}

void require_snapshot(const std::string& filename)
{
    odr::OpenDriveMap map(filename);
    REQUIRE(map.is_valid());
    newmap::v2::MapSnapshotV2 snapshot;
    std::string error;
    REQUIRE(snapshot.Build(map, newmap::v2::BuildOptions(), &error));
    REQUIRE(!snapshot.roads.empty());
    REQUIRE(!snapshot.lanes.empty());
    REQUIRE(!snapshot.reference_points.empty());
    REQUIRE(!snapshot.lane_links.empty() || map.id_to_road.size() == 1);
    REQUIRE(snapshot.Validate(&error));

    const std::vector<std::uint8_t> bytes = snapshot.Serialize(&error);
    REQUIRE(!bytes.empty());
    newmap::v2::MapSnapshotV2 roundtrip;
    REQUIRE(newmap::v2::MapSnapshotV2::Deserialize(bytes.data(), bytes.size(),
                                                  &roundtrip, &error));
    REQUIRE(roundtrip.roads.size() == snapshot.roads.size());
    REQUIRE(roundtrip.lanes.size() == snapshot.lanes.size());
    REQUIRE(roundtrip.lane_points.size() == snapshot.lane_points.size());
    REQUIRE(roundtrip.string_data == snapshot.string_data);
    REQUIRE(roundtrip.routing_edges.size() == snapshot.routing_edges.size());
}

} // namespace

int main(int argc, char** argv)
{
    REQUIRE(argc == 2);
    const std::string root = argv[1];
    require_snapshot(root + "/1111.xodr");
    require_snapshot(root + "/SHIZI.xodr");
    require_snapshot(root + "/Crossing8Course.xodr");

    {
        odr::OpenDriveMap object_map(root + "/tests/data/v2_object_signal.xodr");
        REQUIRE(object_map.is_valid());
        newmap::v2::MapSnapshotV2 object_snapshot;
        std::string object_error;
        REQUIRE(object_snapshot.Build(object_map, newmap::v2::BuildOptions(), &object_error));
        REQUIRE(object_snapshot.objects.size() == 1U);
        REQUIRE(object_snapshot.object_corners.size() == 4U);
        REQUIRE(object_snapshot.object_repeats.size() == 1U);
        REQUIRE(object_snapshot.signals.size() == 1U);
        REQUIRE(object_snapshot.signal_lanes.size() == 2U);
        const std::vector<std::uint8_t> object_bytes =
            object_snapshot.Serialize(&object_error);
        REQUIRE(!object_bytes.empty());
        newmap::v2::MapSnapshotV2 object_roundtrip;
        REQUIRE(newmap::v2::MapSnapshotV2::Deserialize(
            object_bytes.data(), object_bytes.size(), &object_roundtrip, &object_error));
        REQUIRE(object_roundtrip.objects.size() == 1U);
        REQUIRE(object_roundtrip.object_corners.size() == 4U);
        REQUIRE(object_roundtrip.signals.size() == 1U);
    }

    const std::string complex_map = root + "/odrviewer.xodr";
    odr::OpenDriveMap map(complex_map);
    REQUIRE(map.is_valid());
    newmap::v2::MapSnapshotV2 snapshot;
    std::string error;
    REQUIRE(snapshot.Build(map, newmap::v2::BuildOptions(), &error));
    REQUIRE(snapshot.roads.size() == 234U);
    REQUIRE(snapshot.lane_sections.size() == 708U);
    REQUIRE(snapshot.lanes.size() == 1736U);
    REQUIRE(snapshot.roads.size() > 100U);
    REQUIRE(!snapshot.routing_edges.empty());
    for (const newmap::v2::LinkRecord& edge : snapshot.routing_edges)
    {
        const auto type_of = [&](const std::uint32_t lane_index) {
            const newmap::v2::StringRef& ref = snapshot.lanes.at(lane_index).type;
            return std::string(reinterpret_cast<const char*>(snapshot.string_data.data() + ref.offset),
                               static_cast<std::size_t>(ref.size));
        };
        const std::string from_type = type_of(edge.from_lane);
        const std::string to_type = type_of(edge.to_lane);
        REQUIRE(from_type == "driving" || from_type == "bidirectional" ||
               from_type == "entry" || from_type == "exit" ||
               from_type == "onRamp" || from_type == "offRamp" ||
               from_type == "connectingRamp");
        REQUIRE(to_type == "driving" || to_type == "bidirectional" ||
               to_type == "entry" || to_type == "exit" ||
               to_type == "onRamp" || to_type == "offRamp" ||
               to_type == "connectingRamp");
    }

    const double start_s = 10.0;
    const double goal_s = 10.0;
    const int start_lane = -1;
    const int goal_lane = -1;
    const double start_t = lane_center_t(map, "3", 0.0, start_lane, start_s);
    const double goal_t = lane_center_t(map, "7", 0.0, goal_lane, goal_s);
    const odr::Vec3D start_xyz = map.id_to_road.at("3").get_xyz(start_s, start_t, 0.0);
    const odr::Vec3D goal_xyz = map.id_to_road.at("7").get_xyz(goal_s, goal_t, 0.0);
    STCoordinate matched_start;
    STCoordinate matched_goal;
    const std::vector<RouteRoad> route = FindRouteDetailed(
        complex_map, start_xyz[0], start_xyz[1], goal_xyz[0], goal_xyz[1],
        &matched_start, &matched_goal);
    REQUIRE(!route.empty());
    const std::vector<std::string> expected_forward = {
        "3", "593", "4", "5", "614", "6", "622", "7"};
    REQUIRE(route.size() == expected_forward.size());
    for (std::size_t index = 0; index < route.size(); ++index)
    {
        REQUIRE(route[index].road_id == expected_forward[index]);
        REQUIRE(route[index].increasing_s);
    }

    const double reverse_start_t = lane_center_t(map, "7", 0.0, 1, 10.0);
    const double reverse_goal_t = lane_center_t(map, "3", 0.0, 1, 10.0);
    const odr::Vec3D reverse_start_xyz =
        map.id_to_road.at("7").get_xyz(10.0, reverse_start_t, 0.0);
    const odr::Vec3D reverse_goal_xyz =
        map.id_to_road.at("3").get_xyz(10.0, reverse_goal_t, 0.0);
    STCoordinate reverse_start_st;
    STCoordinate reverse_goal_st;
    const std::vector<RouteRoad> reverse_route = FindRouteDetailed(
        complex_map, reverse_start_xyz[0], reverse_start_xyz[1],
        reverse_goal_xyz[0], reverse_goal_xyz[1],
        &reverse_start_st, &reverse_goal_st);
    const std::vector<std::string> expected_reverse = {
        "7", "621", "6", "613", "5", "4", "592", "3"};
    REQUIRE(reverse_route.size() == expected_reverse.size());
    for (std::size_t index = 0; index < reverse_route.size(); ++index)
    {
        REQUIRE(reverse_route[index].road_id == expected_reverse[index]);
        REQUIRE(!reverse_route[index].increasing_s);
    }
    std::vector<newmap::v2::RouteInput> route_input;
    for (const RouteRoad& road : route)
        route_input.push_back(newmap::v2::RouteInput{road.road_id, road.increasing_s});
    REQUIRE(snapshot.SetRoute(route_input, route.front().road_id,
                             matched_start.s, matched_start.t,
                             route.back().road_id, matched_goal.s, matched_goal.t,
                             &error));
    REQUIRE(snapshot.has_route);
    REQUIRE(snapshot.route.size() == route.size());
    const std::vector<std::uint8_t> bytes = snapshot.Serialize(&error);
    REQUIRE(!bytes.empty());
    REQUIRE(bytes.size() < 16U * 1024U * 1024U);
    newmap::v2::MapSnapshotV2 roundtrip;
    REQUIRE(newmap::v2::MapSnapshotV2::Deserialize(bytes.data(), bytes.size(),
                                                  &roundtrip, &error));
    REQUIRE(roundtrip.has_route);
    REQUIRE(roundtrip.route.size() == route.size());
    REQUIRE(roundtrip.roads.size() == 234U);
    REQUIRE(roundtrip.routing_edges.size() == snapshot.routing_edges.size());

    std::vector<std::uint8_t> corrupt = bytes;
    corrupt[0] = 'X';
    newmap::v2::MapSnapshotV2 rejected;
    REQUIRE(!newmap::v2::MapSnapshotV2::Deserialize(corrupt.data(), corrupt.size(),
                                                   &rejected, &error));
    corrupt = bytes;
    const std::size_t first_section_offset =
        sizeof(newmap::v2::SnapshotHeader) + 24U;
    corrupt[first_section_offset] ^= 0x01U;
    REQUIRE(!newmap::v2::MapSnapshotV2::Deserialize(corrupt.data(), corrupt.size(),
                                                   &rejected, &error));
    REQUIRE(!newmap::v2::MapSnapshotV2::Deserialize(bytes.data(), bytes.size() - 1U,
                                                   &rejected, &error));

    newmap::v2::MapSnapshotV2 invalid_reference = snapshot;
    invalid_reference.roads.front().id.size =
        invalid_reference.string_data.size() + 1U;
    REQUIRE(invalid_reference.Serialize(&error).empty());

    odr::OpenDriveMap invalid_map(root + "/tests/data/parser_empty.xodr");
    newmap::v2::MapSnapshotV2 invalid_snapshot;
    REQUIRE(!invalid_snapshot.Build(invalid_map, newmap::v2::BuildOptions(), &error));

    std::cout << "map_snapshot_v2_test: OK roads=" << snapshot.roads.size()
              << " lanes=" << snapshot.lanes.size()
              << " routing_edges=" << snapshot.routing_edges.size()
              << " payload_bytes=" << bytes.size() << '\n';
    return 0;
}
