#include "LegacyLaneTopology.h"
#include "OpenDriveMap.h"

#include "TestSupport.h"
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
    REQUIRE(argc == 2);
    std::string error;
    int key = 0;
    REQUIRE(newmap::legacy::EncodeLaneKey(10, -2, 100, 1000, &key, &error));
    REQUIRE(key == 98);
    REQUIRE(!newmap::legacy::EncodeLaneKey(0, -1, 100, 1000, &key, &error));
    REQUIRE(!newmap::legacy::EncodeLaneKey(100, -1, 100, 1000, &key, &error));
    REQUIRE(!newmap::legacy::EncodeLaneKey(1, -1, 100, 1000, nullptr, &error));

    const odr::OpenDriveMap map(
        std::string(argv[1]) + "/tests/data/topology_contact_end.xodr");
    std::vector<newmap::legacy::LaneRelation> successors;
    std::vector<newmap::legacy::LaneRelation> predecessors;
    REQUIRE(newmap::legacy::BuildReferenceLineRelations(map, &successors, &error));
    REQUIRE(successors.size() == 4);
    REQUIRE(newmap::legacy::InvertRelations(successors, &predecessors, &error));
    REQUIRE(predecessors.size() == successors.size());
    for (std::size_t index = 0; index < successors.size(); ++index)
    {
        REQUIRE(predecessors[index].source_road_id == successors[index].target_road_id);
        REQUIRE(predecessors[index].source_lane_id == successors[index].target_lane_id);
        REQUIRE(predecessors[index].target_road_id == successors[index].source_road_id);
        REQUIRE(predecessors[index].target_lane_id == successors[index].source_lane_id);
    }

    int successor_ids[3][30][2]{};
    int predecessor_ids[3][30][2]{};
    REQUIRE(newmap::legacy::StoreRelations(successors, successor_ids, "successor", &error));
    REQUIRE(newmap::legacy::StoreRelations(predecessors, predecessor_ids, "predecessor", &error));
    const auto has_relation = [](const int (&relations)[3][30][2],
                                 const int road, const int source,
                                 const int target) {
        return relations[road][source][0] == target ||
               relations[road][source][1] == target;
    };
    REQUIRE(has_relation(successor_ids, 1, 9, 21));
    REQUIRE(has_relation(successor_ids, 1, 11, 19));
    REQUIRE(has_relation(successor_ids, 2, 19, 11));
    REQUIRE(has_relation(successor_ids, 2, 21, 9));
    REQUIRE(has_relation(predecessor_ids, 2, 21, 9));
    REQUIRE(has_relation(predecessor_ids, 1, 9, 21));
    REQUIRE(successor_ids[2][19][0] != 9 && successor_ids[2][19][1] != 9);

    // Duplicates are idempotent; a third distinct target exceeds capacity
    // before the next array slot can be touched.
    successors.push_back(successors.front());
    REQUIRE(newmap::legacy::StoreRelations(successors, successor_ids, "successor", &error));
    successors.push_back({1, -1, 1, -2});
    successors.push_back({1, -1, 1, 1});
    REQUIRE(!newmap::legacy::StoreRelations(successors, successor_ids, "successor", &error));
    REQUIRE(error.find("capacity") != std::string::npos);
    REQUIRE(!newmap::legacy::StoreRelations(successors, successor_ids, "successor", nullptr));

    const std::vector<newmap::legacy::LaneRelation> colliding{
        {1, -1, 2, -1}, {2, -11, 1, -1}};
    REQUIRE(!newmap::legacy::StoreRelations(colliding, successor_ids,
                                            "successor", &error));
    REQUIRE(error.find("collide") != std::string::npos);

    const odr::OpenDriveMap sections(
        std::string(argv[1]) + "/tests/data/legacy_topology_sections.xodr");
    REQUIRE(!newmap::legacy::BuildReferenceLineRelations(sections, &successors, &error));
    REQUIRE(error.find("laneSection") != std::string::npos);
    REQUIRE(successors.empty());
    REQUIRE(!newmap::legacy::BuildReferenceLineRelations(map, nullptr, &error));
    REQUIRE(!newmap::legacy::InvertRelations({}, nullptr, &error));

    const odr::OpenDriveMap nonnumeric(
        std::string(argv[1]) + "/tests/data/parser_border_only.xodr");
    REQUIRE(!newmap::legacy::BuildReferenceLineRelations(nonnumeric, &successors,
                                                         &error));
    REQUIRE(error.find("canonical positive legacy integer") != std::string::npos);

    std::cout << "legacy_lane_topology_test: OK\n";
    return 0;
}
