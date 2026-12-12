#include "RoutingGraph.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace odr
{

RoutingGraphEdge::RoutingGraphEdge(LaneKey from, LaneKey to, double weight) : from(from), to(to), weight(weight) {}

WeightedLaneKey::WeightedLaneKey(const LaneKey& lane_key, double weight) : LaneKey(lane_key), weight(weight) {}

WeightedLaneKey::WeightedLaneKey(std::string road_id, double lanesection_s0, int lane_id, double weight) :
    LaneKey(road_id, lanesection_s0, lane_id), weight(weight)
{
}

void RoutingGraph::add_edge(const RoutingGraphEdge& edge)
{
    if (!std::isfinite(edge.weight) || edge.weight < 0.0)
        throw std::invalid_argument("routing edge weight must be finite and non-negative");

    // Keep one edge per ordered pair.  Apart from making successor queries
    // unambiguous, retaining the cheapest duplicate is important when an
    // OpenDRIVE link is declared from both ends with slightly different
    // section-length estimates.
    auto& successors = this->lane_key_to_successors[edge.from];
    double existing_weight = std::numeric_limits<double>::infinity();
    for (const WeightedLaneKey& successor : successors)
    {
        if (std::equal_to<LaneKey>{}(successor, edge.to))
            existing_weight = std::min(existing_weight, successor.weight);
    }
    if (existing_weight <= edge.weight)
        return;

    for (auto iter = successors.begin(); iter != successors.end();)
    {
        if (std::equal_to<LaneKey>{}(*iter, edge.to))
            iter = successors.erase(iter);
        else
            ++iter;
    }

    auto& predecessors = this->lane_key_to_predecessors[edge.to];
    for (auto iter = predecessors.begin(); iter != predecessors.end();)
    {
        if (std::equal_to<LaneKey>{}(*iter, edge.from))
            iter = predecessors.erase(iter);
        else
            ++iter;
    }

    for (auto iter = this->edges.begin(); iter != this->edges.end();)
    {
        if (std::equal_to<LaneKey>{}(iter->from, edge.from) && std::equal_to<LaneKey>{}(iter->to, edge.to))
            iter = this->edges.erase(iter);
        else
            ++iter;
    }

    this->edges.insert(edge);
    successors.insert(WeightedLaneKey(edge.to, edge.weight));
    predecessors.insert(WeightedLaneKey(edge.from, edge.weight));
}

std::vector<LaneKey> RoutingGraph::get_lane_successors(const LaneKey& lane_key) const
{
    const auto iter = this->lane_key_to_successors.find(lane_key);
    if (iter == this->lane_key_to_successors.end())
        return {};

    std::unordered_set<LaneKey> unique_lane_keys;
    for (const WeightedLaneKey& successor : iter->second)
        unique_lane_keys.insert(successor);

    std::vector<LaneKey> successor_lane_keys(unique_lane_keys.begin(), unique_lane_keys.end());
    std::sort(successor_lane_keys.begin(), successor_lane_keys.end(), std::less<LaneKey>{});
    return successor_lane_keys;
}

std::vector<LaneKey> RoutingGraph::get_lane_predecessors(const LaneKey& lane_key) const
{
    const auto iter = this->lane_key_to_predecessors.find(lane_key);
    if (iter == this->lane_key_to_predecessors.end())
        return {};

    std::unordered_set<LaneKey> unique_lane_keys;
    for (const WeightedLaneKey& predecessor : iter->second)
        unique_lane_keys.insert(predecessor);

    std::vector<LaneKey> predecessor_lane_keys(unique_lane_keys.begin(), unique_lane_keys.end());
    std::sort(predecessor_lane_keys.begin(), predecessor_lane_keys.end(), std::less<LaneKey>{});
    return predecessor_lane_keys;
}

std::vector<LaneKey> RoutingGraph::shortest_path(const LaneKey& from, const LaneKey& to) const
{
    if (std::equal_to<LaneKey>{}(from, to))
        return {from};

    struct QueueEntry
    {
        double  distance;
        LaneKey lane_key;
    };
    struct FurthestFirst
    {
        bool operator()(const QueueEntry& lhs, const QueueEntry& rhs) const
        {
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            // Deterministic tie-breaking makes routes and tests reproducible
            // despite the unordered adjacency containers.
            return std::less<LaneKey>{}(rhs.lane_key, lhs.lane_key);
        }
    };

    std::priority_queue<QueueEntry, std::vector<QueueEntry>, FurthestFirst> open_set;
    std::unordered_map<LaneKey, double> distances;
    std::unordered_map<LaneKey, LaneKey> previous;
    distances.emplace(from, 0.0);
    open_set.push({0.0, from});

    bool reached = false;
    while (!open_set.empty())
    {
        const QueueEntry current = open_set.top();
        open_set.pop();

        const auto current_distance = distances.find(current.lane_key);
        if (current_distance == distances.end() || current.distance > current_distance->second)
            continue; // stale queue entry after a decrease-key

        if (std::equal_to<LaneKey>{}(current.lane_key, to))
        {
            reached = true;
            break;
        }

        const auto successors = this->lane_key_to_successors.find(current.lane_key);
        if (successors == this->lane_key_to_successors.end())
            continue;

        for (const WeightedLaneKey& successor : successors->second)
        {
            // Public adjacency members are retained for API compatibility, so
            // guard against callers having inserted an invalid edge directly.
            if (!std::isfinite(successor.weight) || successor.weight < 0.0)
                continue;

            const double candidate = current.distance + successor.weight;
            if (!std::isfinite(candidate))
                continue;

            const LaneKey& successor_key = successor;
            auto successor_distance = distances.find(successor_key);
            if (successor_distance != distances.end() && candidate >= successor_distance->second)
                continue;

            if (successor_distance == distances.end())
                distances.emplace(successor_key, candidate);
            else
                successor_distance->second = candidate;

            auto predecessor = previous.find(successor_key);
            if (predecessor == previous.end())
                previous.emplace(successor_key, current.lane_key);
            else
                predecessor->second = current.lane_key;

            open_set.push({candidate, successor_key});
        }
    }

    if (!reached)
        return {};

    std::vector<LaneKey> path{to};
    LaneKey current = to;
    while (!std::equal_to<LaneKey>{}(current, from))
    {
        const auto predecessor = previous.find(current);
        if (predecessor == previous.end())
            return {}; // inconsistent externally-mutated graph
        current = predecessor->second;
        path.push_back(current);
    }
    std::reverse(path.begin(), path.end());
    return path;
}

} // namespace odr
