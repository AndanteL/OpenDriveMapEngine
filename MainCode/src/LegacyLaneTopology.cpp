#include "LegacyLaneTopology.h"

#include <cerrno>
#include <cstdlib>
#include <cstdint>
#include <limits>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>

namespace newmap
{
namespace legacy
{
namespace
{

bool Fail(std::string* error, const std::string& message)
{
    if (error)
        *error = message;
    return false;
}

bool ParseCanonicalPositiveRoadId(const std::string& text, int* road_id)
{
    if (road_id == nullptr || text.empty())
        return false;
    errno = 0;
    char* end = nullptr;
    const long long value = std::strtoll(text.c_str(), &end, 10);
    if (errno == ERANGE || end == text.c_str() || *end != '\0' ||
        value <= 0 || value > std::numeric_limits<int>::max() ||
        text != std::to_string(value))
        return false;
    *road_id = static_cast<int>(value);
    return true;
}

} // namespace

bool EncodeLaneKey(const int road_id, const int lane_id,
                   const int road_capacity, const int lane_key_capacity,
                   int* encoded, std::string* error)
{
    if (error)
        error->clear();
    if (encoded == nullptr)
        return Fail(error, "legacy lane-key output must not be null");
    const std::int64_t key = static_cast<std::int64_t>(road_id) * 10 + lane_id;
    if (road_id <= 0 || road_id >= road_capacity || key <= 0 ||
        key >= lane_key_capacity)
        return Fail(error, "road/lane ids cannot be represented by legacy V1 topology key");
    *encoded = static_cast<int>(key);
    return true;
}

bool BuildReferenceLineRelations(const odr::OpenDriveMap& map,
                                 std::vector<LaneRelation>* successors,
                                 std::string* error)
{
    if (error)
        error->clear();
    if (successors == nullptr)
        return Fail(error, "legacy topology output must not be null");
    successors->clear();
    if (!map.is_valid())
        return Fail(error, map.get_parse_error());

    // One raw lane id per road is all that can be represented without a
    // laneSection dimension in the old fixed arrays.
    for (const auto& road_entry : map.id_to_road)
    {
        const odr::Road& road = road_entry.second;
        int road_id = 0;
        if (!ParseCanonicalPositiveRoadId(road.id, &road_id))
            return Fail(error, "road id '" + road.id +
                               "' is not a canonical positive legacy integer");
        if (road.s_to_lanesection.size() != 1)
            return Fail(error, "road " + road.id +
                               " has no unambiguous legacy V1 laneSection");
    }

    const odr::LaneTopology topology =
        odr::BuildLaneTopology(map.id_to_road, map.id_to_junction);
    std::set<std::tuple<int, int, int, int>> unique;
    for (const odr::LaneConnections* connections :
         {&topology.begin_connections, &topology.end_connections})
    {
        for (const auto& source_entry : *connections)
        {
            const odr::LaneKey& source = source_entry.first;
            for (const odr::LaneConnectionTarget& target : source_entry.second)
            {
                LaneRelation relation;
                if (!ParseCanonicalPositiveRoadId(source.road_id,
                                                  &relation.source_road_id) ||
                    !ParseCanonicalPositiveRoadId(target.lane.road_id,
                                                  &relation.target_road_id))
                    return Fail(error, "topology road id is not an integer");
                relation.source_lane_id = source.lane_id;
                relation.target_lane_id = target.lane.lane_id;
                if (!unique.emplace(relation.source_road_id,
                                    relation.source_lane_id,
                                    relation.target_road_id,
                                    relation.target_lane_id).second)
                    continue;
                successors->push_back(relation);
            }
        }
    }
    return true;
}

bool InvertRelations(const std::vector<LaneRelation>& successors,
                     std::vector<LaneRelation>* predecessors,
                     std::string* error)
{
    if (error)
        error->clear();
    if (predecessors == nullptr)
        return Fail(error, "legacy predecessor output must not be null");
    predecessors->clear();
    predecessors->reserve(successors.size());
    for (const LaneRelation& relation : successors)
        predecessors->push_back({relation.target_road_id,
                                 relation.target_lane_id,
                                 relation.source_road_id,
                                 relation.source_lane_id});
    return true;
}

} // namespace legacy
} // namespace newmap
