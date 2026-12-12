#pragma once

#include "LaneTopology.h"
#include "OpenDriveMap.h"

#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace newmap
{
namespace legacy
{

// The frozen V1 ABI encodes road_id * 10 + lane_id and has no laneSection or
// contact-point field. This sparse form is converted to the fixed arrays only
// after the exact same checks have passed.
struct LaneRelation
{
    int source_road_id = 0;
    int source_lane_id = 0;
    int target_road_id = 0;
    int target_lane_id = 0;
};

bool EncodeLaneKey(int road_id, int lane_id, int road_capacity,
                   int lane_key_capacity, int* encoded, std::string* error);

bool BuildReferenceLineRelations(const odr::OpenDriveMap& map,
                                 std::vector<LaneRelation>* successors,
                                 std::string* error);

bool InvertRelations(const std::vector<LaneRelation>& successors,
                     std::vector<LaneRelation>* predecessors,
                     std::string* error);

template<std::size_t RoadCapacity, std::size_t LaneKeyCapacity,
         std::size_t ConnectionCapacity>
bool StoreRelations(const std::vector<LaneRelation>& relations,
                    int (&output)[RoadCapacity][LaneKeyCapacity][ConnectionCapacity],
                    const char* relation_name,
                    std::string* error)
{
    if (error)
        error->clear();
    const auto fail = [error](const std::string& message) {
        if (error)
            *error = message;
        return false;
    };
    using Source = std::pair<int, int>;
    std::map<Source, std::set<int>> grouped;
    std::map<int, std::pair<int, int>> key_owners;
    const auto register_key = [&key_owners, &fail](
        const int key, const int road, const int lane) {
        const std::pair<int, int> identity(road, lane);
        const auto inserted = key_owners.emplace(key, identity);
        return inserted.second || inserted.first->second == identity ||
               fail("different road/lane identities collide in legacy V1 topology key " +
                    std::to_string(key));
    };
    for (const LaneRelation& relation : relations)
    {
        int source_key = 0;
        int target_key = 0;
        if (!EncodeLaneKey(relation.source_road_id, relation.source_lane_id,
                           static_cast<int>(RoadCapacity),
                           static_cast<int>(LaneKeyCapacity), &source_key,
                           error) ||
            !EncodeLaneKey(relation.target_road_id, relation.target_lane_id,
                           static_cast<int>(RoadCapacity),
                           static_cast<int>(LaneKeyCapacity), &target_key,
                           error))
            return false;
        if (!register_key(source_key, relation.source_road_id,
                          relation.source_lane_id) ||
            !register_key(target_key, relation.target_road_id,
                          relation.target_lane_id))
            return false;
        grouped[{relation.source_road_id, source_key}].insert(target_key);
    }
    // Validate every source before modifying any destination. Repeated calls
    // replace only their own source slots, making updates idempotent without
    // relying on stale data elsewhere in the fixed ABI array.
    for (const auto& entry : grouped)
        if (entry.second.size() > ConnectionCapacity)
            return fail(std::string(relation_name) +
                        " exceeds legacy V1 capacity for lane key " +
                        std::to_string(entry.first.second));
    for (const auto& entry : grouped)
    {
        int (&slots)[ConnectionCapacity] =
            output[entry.first.first][entry.first.second];
        std::size_t index = 0;
        for (const int target : entry.second)
            slots[index++] = target;
        for (; index < ConnectionCapacity; ++index)
            slots[index] = 0;
    }
    return true;
}

} // namespace legacy
} // namespace newmap
