/**
 * @file FindRoute.cpp
 * @brief Direction-aware road routing and Cartesian-to-OpenDRIVE matching.
 */

#include "../include/FindRoute.h"

#include "../../include/OpenDriveMap.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <utility>

STCoordinate startST_global{0, 0.0, 0.0};
STCoordinate goalST_global{0, 0.0, 0.0};

namespace
{

constexpr int    kForward = 0; // increasing OpenDRIVE s
constexpr int    kBackward = 1;
constexpr double kHeightTolerance = 5.0;
constexpr double kOrientationMatchTolerance = 0.05;
constexpr double kComparisonTolerance = 1e-10;
constexpr double kDefaultMaximumMatchDistance = 20.0;

class Graph
{
public:
    explicit Graph(std::size_t node_count) : adjacency_(node_count) {}

    void add_edge(const int from, const int to, const double cost)
    {
        if (from < 0 || to < 0 || static_cast<std::size_t>(from) >= adjacency_.size() || static_cast<std::size_t>(to) >= adjacency_.size() ||
            !std::isfinite(cost) || cost < 0.0)
            return;

        for (Edge& edge : adjacency_[from])
        {
            if (edge.to == to)
            {
                edge.cost = std::min(edge.cost, cost);
                return;
            }
        }
        adjacency_[from].push_back({to, cost});
    }

    const std::vector<Edge>& neighbors(const int node) const { return adjacency_.at(static_cast<std::size_t>(node)); }
    std::size_t              size() const { return adjacency_.size(); }

private:
    std::vector<std::vector<Edge>> adjacency_;
};

struct SurfaceSample
{
    SurfaceSample() { orientation_distance_sq.fill(std::numeric_limits<double>::infinity()); }

    double score = std::numeric_limits<double>::infinity();
    double reference_distance_sq = std::numeric_limits<double>::infinity();
    double raw_t = 0.0;
    std::array<double, 2> orientation_distance_sq;
};

struct RoadMatch
{
    RoadMatch() { orientation_distance_sq.fill(std::numeric_limits<double>::infinity()); }

    int road_index = -1;
    double s = 0.0;
    double t = 0.0;
    double distance_sq = std::numeric_limits<double>::infinity();
    double reference_distance_sq = std::numeric_limits<double>::infinity();
    std::array<double, 2> orientation_distance_sq;
};

struct SearchResult
{
    std::vector<int> nodes;
    double cost = std::numeric_limits<double>::infinity();
};

bool is_traversable_lane_type(const std::string& type)
{
    return type == "driving" || type == "entry" || type == "exit" || type == "onRamp" || type == "offRamp" ||
           type == "connectingRamp" || type == "bidirectional";
}

bool lane_travels_forward(const odr::Road& road, const int lane_id)
{
    if (lane_id == 0)
        return false;
    return road.left_hand_traffic ? lane_id > 0 : lane_id < 0;
}

bool lane_matches_orientation(const odr::Road& road, const odr::Lane& lane, const int orientation)
{
    return lane.id != 0 && is_traversable_lane_type(lane.type) &&
           (lane.type == "bidirectional" || lane_travels_forward(road, lane.id) == (orientation == kForward));
}

int lane_link_at_entry(const odr::Lane& lane, const int orientation)
{
    // A forward traversal enters a lane/road at s=start, whose reciprocal
    // declaration is predecessor. A backward traversal enters at s=end, whose
    // reciprocal declaration is successor.
    return orientation == kForward ? lane.predecessor : lane.successor;
}

bool target_reciprocal_allows(const odr::Lane& target_lane,
                              const int target_orientation,
                              const int source_lane_id)
{
    const int reciprocal_source =
        lane_link_at_entry(target_lane, target_orientation);
    return reciprocal_source == 0 || reciprocal_source == source_lane_id;
}

bool target_declares_compatible_connection(
    const odr::Road& source,
    const odr::LaneSection& source_section,
    const int source_orientation,
    const odr::Road& target,
    const odr::LaneSection& target_section,
    const int target_orientation,
    bool& saw_target_declaration)
{
    saw_target_declaration = false;
    for (const auto& lane_entry : target_section.id_to_lane)
    {
        const odr::Lane& target_lane = lane_entry.second;
        if (!lane_matches_orientation(target, target_lane,
                                      target_orientation))
            continue;

        const int source_lane_id =
            lane_link_at_entry(target_lane, target_orientation);
        if (source_lane_id == 0)
            continue;
        saw_target_declaration = true;

        const auto source_lane =
            source_section.id_to_lane.find(source_lane_id);
        if (source_lane != source_section.id_to_lane.end() &&
            lane_matches_orientation(source, source_lane->second,
                                     source_orientation))
            return true;
    }
    return false;
}

double squared_planar_distance(const odr::Vec3D& xyz, const Point& point)
{
    const double dx = xyz[0] - point.x;
    const double dy = xyz[1] - point.y;
    return dx * dx + dy * dy;
}

double squared_distance(const odr::Vec3D& xyz, const Point& point, const bool use_height)
{
    double result = squared_planar_distance(xyz, point);
    if (use_height)
    {
        const double dz = xyz[2] - point.z;
        result += dz * dz;
    }
    return result;
}

double planar_distance(const odr::Vec3D& lhs, const odr::Vec3D& rhs)
{
    const double dx = lhs[0] - rhs[0];
    const double dy = lhs[1] - rhs[1];
    return std::sqrt(dx * dx + dy * dy);
}

SurfaceSample evaluate_road_at_s(const odr::Road& road, const double requested_s, const Point& point)
{
    SurfaceSample result;
    if (road.s_to_lanesection.empty() || road.length < 0.0)
        return result;

    const double s = std::max(0.0, std::min(road.length, requested_s));
    const double lanesec_s0 = road.get_lanesection_s0(s);
    if (!std::isfinite(lanesec_s0))
        return result;

    const odr::LaneSection& lanesec = road.s_to_lanesection.at(lanesec_s0);
    odr::Vec3D e_t{0.0, 0.0, 0.0};
    const odr::Vec3D reference = road.get_xyz(s, 0.0, 0.0, nullptr, &e_t, nullptr);
    const double et_planar_norm_sq = e_t[0] * e_t[0] + e_t[1] * e_t[1];
    if (et_planar_norm_sq <= std::numeric_limits<double>::epsilon())
        return result;

    result.raw_t = ((point.x - reference[0]) * e_t[0] + (point.y - reference[1]) * e_t[1]) / et_planar_norm_sq;
    result.reference_distance_sq = squared_planar_distance(reference, point);
    const bool use_height = std::isfinite(point.z) && point.z != 0.0;

    for (const auto& id_lane : lanesec.id_to_lane)
    {
        const odr::Lane& lane = id_lane.second;
        if (lane.id == 0 || !is_traversable_lane_type(lane.type))
            continue;

        const int inner_lane_id = lane.id > 0 ? lane.id - 1 : lane.id + 1;
        const auto inner_lane = lanesec.id_to_lane.find(inner_lane_id);
        const double inner_t = inner_lane == lanesec.id_to_lane.end() ? 0.0 : inner_lane->second.outer_border.get(s);
        const double outer_t = lane.outer_border.get(s);
        const double lower_t = std::min(inner_t, outer_t);
        const double upper_t = std::max(inner_t, outer_t);
        const double lane_t = std::max(lower_t, std::min(upper_t, result.raw_t));
        const odr::Vec3D lane_point = road.get_xyz(s, lane_t, 0.0);

        if (use_height && std::abs(lane_point[2] - point.z) > kHeightTolerance)
            continue;

        const double candidate = squared_distance(lane_point, point, use_height);
        const int orientation = lane_travels_forward(road, lane.id) ? kForward : kBackward;
        result.orientation_distance_sq[orientation] = std::min(result.orientation_distance_sq[orientation], candidate);
        if (lane.type == "bidirectional")
        {
            const int opposite_orientation = orientation == kForward ? kBackward : kForward;
            result.orientation_distance_sq[opposite_orientation] =
                std::min(result.orientation_distance_sq[opposite_orientation], candidate);
        }
        result.score = std::min(result.score, candidate);
    }
    return result;
}

bool better_sample(const SurfaceSample& candidate, const SurfaceSample& current)
{
    if (candidate.score + kComparisonTolerance < current.score)
        return true;
    return std::abs(candidate.score - current.score) <= kComparisonTolerance &&
           candidate.reference_distance_sq + kComparisonTolerance < current.reference_distance_sq;
}

RoadMatch match_position(const std::vector<const odr::Road*>& roads,
                         const Point& point,
                         const double maximum_match_distance)
{
    RoadMatch best;
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(maximum_match_distance) ||
        maximum_match_distance <= 0.0)
        return best;
    bool best_is_junction_road = true;

    for (std::size_t road_index = 0; road_index < roads.size(); ++road_index)
    {
        const odr::Road& road = *roads[road_index];
        if (!std::isfinite(road.length) || road.length <= 0.0 ||
            road.s_to_lanesection.empty())
            continue;

        // Coarse sampling avoids RefLine::match's global-unimodality assumption.
        // A bounded local golden search then gives centimetre-level s accuracy.
        const double desired_intervals = std::ceil(road.length / 2.0);
        const std::size_t intervals = desired_intervals >= 5000.0
                                          ? 5000U
                                          : std::max<std::size_t>(
                                                1U, static_cast<std::size_t>(
                                                        desired_intervals));
        const double step = road.length / static_cast<double>(intervals);

        double road_best_s = 0.0;
        SurfaceSample road_best;
        for (std::size_t sample_index = 0; sample_index <= intervals; ++sample_index)
        {
            const double s = sample_index == intervals ? road.length : static_cast<double>(sample_index) * step;
            const SurfaceSample candidate = evaluate_road_at_s(road, s, point);
            if (better_sample(candidate, road_best))
            {
                road_best = candidate;
                road_best_s = s;
            }
        }

        if (!std::isfinite(road_best.score))
            continue;

        double lower = std::max(0.0, road_best_s - step);
        double upper = std::min(road.length, road_best_s + step);
        if (upper > lower)
        {
            constexpr double golden_ratio = 0.6180339887498948482;
            double left = upper - golden_ratio * (upper - lower);
            double right = lower + golden_ratio * (upper - lower);
            SurfaceSample left_sample = evaluate_road_at_s(road, left, point);
            SurfaceSample right_sample = evaluate_road_at_s(road, right, point);
            for (int iteration = 0; iteration < 36; ++iteration)
            {
                if (left_sample.score <= right_sample.score)
                {
                    upper = right;
                    right = left;
                    right_sample = left_sample;
                    left = upper - golden_ratio * (upper - lower);
                    left_sample = evaluate_road_at_s(road, left, point);
                }
                else
                {
                    lower = left;
                    left = right;
                    left_sample = right_sample;
                    right = lower + golden_ratio * (upper - lower);
                    right_sample = evaluate_road_at_s(road, right, point);
                }
            }

            for (const double candidate_s : {lower, left, right, upper, 0.5 * (lower + upper)})
            {
                const SurfaceSample candidate = evaluate_road_at_s(road, candidate_s, point);
                if (better_sample(candidate, road_best))
                {
                    road_best = candidate;
                    road_best_s = candidate_s;
                }
            }
        }

        const bool candidate_is_junction_road = road.junction != "-1" && !road.junction.empty();
        bool replace = road_best.score + kComparisonTolerance < best.distance_sq;
        if (!replace && std::abs(road_best.score - best.distance_sq) <= kComparisonTolerance)
        {
            if (road_best.reference_distance_sq + kComparisonTolerance < best.reference_distance_sq)
                replace = true;
            else if (std::abs(road_best.reference_distance_sq - best.reference_distance_sq) <= kComparisonTolerance &&
                     best_is_junction_road && !candidate_is_junction_road)
                replace = true;
        }

        if (replace)
        {
            best.road_index = static_cast<int>(road_index);
            best.s = road_best_s;
            best.t = road_best.raw_t;
            best.distance_sq = road_best.score;
            best.reference_distance_sq = road_best.reference_distance_sq;
            best.orientation_distance_sq = road_best.orientation_distance_sq;
            best_is_junction_road = candidate_is_junction_road;
        }
    }
    if (best.distance_sq > maximum_match_distance * maximum_match_distance)
        return RoadMatch{};
    return best;
}

bool state_is_drivable(const odr::Road& road, const int orientation)
{
    if (road.s_to_lanesection.empty())
        return false;

    std::vector<const odr::LaneSection*> sections;
    sections.reserve(road.s_to_lanesection.size());
    if (orientation == kForward)
    {
        for (const auto& section : road.s_to_lanesection)
            sections.push_back(&section.second);
    }
    else
    {
        for (auto section = road.s_to_lanesection.rbegin();
             section != road.s_to_lanesection.rend(); ++section)
            sections.push_back(&section->second);
    }

    std::vector<int> reachable_lane_ids;
    for (const auto& lane_entry : sections.front()->id_to_lane)
        if (lane_matches_orientation(road, lane_entry.second, orientation))
            reachable_lane_ids.push_back(lane_entry.first);
    if (reachable_lane_ids.empty())
        return false;

    for (std::size_t section_index = 1;
         section_index < sections.size(); ++section_index)
    {
        const odr::LaneSection& source = *sections[section_index - 1];
        const odr::LaneSection& target = *sections[section_index];
        std::vector<int> next_reachable;
        for (const int source_lane_id : reachable_lane_ids)
        {
            const auto source_lane = source.id_to_lane.find(source_lane_id);
            if (source_lane == source.id_to_lane.end())
                continue;
            const int declared_target = orientation == kForward
                                            ? source_lane->second.successor
                                            : source_lane->second.predecessor;
            int target_lane_id = declared_target;
            if (target_lane_id == 0)
            {
                // Some older maps omit same-id internal links. Infer only the
                // unambiguous same-id continuation and reject a conflicting
                // reciprocal declaration.
                target_lane_id = source_lane_id;
                const auto implicit_target =
                    target.id_to_lane.find(target_lane_id);
                if (implicit_target == target.id_to_lane.end())
                    continue;
                if (!target_reciprocal_allows(implicit_target->second,
                                              orientation,
                                              source_lane_id))
                    continue;
            }

            const auto target_lane = target.id_to_lane.find(target_lane_id);
            if (target_lane == target.id_to_lane.end() ||
                !lane_matches_orientation(road, target_lane->second, orientation))
                continue;
            if (!target_reciprocal_allows(target_lane->second,
                                          orientation,
                                          source_lane_id))
                continue;
            if (std::find(next_reachable.begin(), next_reachable.end(),
                          target_lane_id) == next_reachable.end())
                next_reachable.push_back(target_lane_id);
        }
        if (next_reachable.empty())
            return false;
        reachable_lane_ids.swap(next_reachable);
    }
    return true;
}

bool resolve_target_orientation(const odr::Road& source,
                                const odr::Road& target,
                                const odr::RoadLink& link,
                                int& target_orientation)
{
    if (link.contact_point == odr::RoadLink::ContactPoint_Start)
    {
        target_orientation = kForward;
        return true;
    }
    if (link.contact_point == odr::RoadLink::ContactPoint_End)
    {
        target_orientation = kBackward;
        return true;
    }

    // Some exporters omit contactPoint. Infer it only from an unambiguous
    // reciprocal road link instead of silently assuming start-to-end.
    const bool enters_start = target.predecessor.type == odr::RoadLink::Type_Road && target.predecessor.id == source.id;
    const bool enters_end = target.successor.type == odr::RoadLink::Type_Road && target.successor.id == source.id;
    if (enters_start == enters_end)
        return false;
    target_orientation = enters_start ? kForward : kBackward;
    return true;
}

bool direct_lane_connection_exists(const odr::Road& source,
                                   const int source_orientation,
                                   const odr::Road& target,
                                   const int target_orientation)
{
    if (source.s_to_lanesection.empty() || target.s_to_lanesection.empty())
        return false;

    const odr::LaneSection& source_lanesec = source_orientation == kForward ? source.s_to_lanesection.rbegin()->second
                                                                            : source.s_to_lanesection.begin()->second;
    const odr::LaneSection& target_lanesec = target_orientation == kForward ? target.s_to_lanesection.begin()->second
                                                                            : target.s_to_lanesection.rbegin()->second;
    bool saw_declared_lane_link = false;
    for (const auto& id_lane : source_lanesec.id_to_lane)
    {
        const odr::Lane& source_lane = id_lane.second;
        if (!lane_matches_orientation(source, source_lane, source_orientation))
            continue;

        const int target_lane_id = source_orientation == kForward ? source_lane.successor : source_lane.predecessor;
        if (target_lane_id == 0)
            continue;
        saw_declared_lane_link = true;
        const auto target_lane = target_lanesec.id_to_lane.find(target_lane_id);
        if (target_lane != target_lanesec.id_to_lane.end() &&
            lane_matches_orientation(target, target_lane->second,
                                     target_orientation) &&
            target_reciprocal_allows(target_lane->second,
                                     target_orientation,
                                     source_lane.id))
            return true;
    }

    if (saw_declared_lane_link)
        return false;

    // If the source omits lane links but the target declares reciprocal links,
    // use only those declarations. Fall back to road-level connectivity solely
    // when neither boundary declares lane-level connectivity.
    bool saw_target_declaration = false;
    if (target_declares_compatible_connection(
            source, source_lanesec, source_orientation,
            target, target_lanesec, target_orientation,
            saw_target_declaration))
        return true;
    return !saw_target_declaration &&
           state_is_drivable(source, source_orientation) &&
           state_is_drivable(target, target_orientation);
}

bool junction_lane_connection_exists(const odr::Road& incoming,
                                     const int incoming_orientation,
                                     const odr::Road& connecting,
                                     const int connecting_orientation,
                                     const odr::JunctionConnection& connection)
{
    if (incoming.s_to_lanesection.empty() || connecting.s_to_lanesection.empty())
        return false;
    const odr::LaneSection& incoming_lanesec = incoming_orientation == kForward ? incoming.s_to_lanesection.rbegin()->second
                                                                                : incoming.s_to_lanesection.begin()->second;
    const odr::LaneSection& connecting_lanesec = connecting_orientation == kForward ? connecting.s_to_lanesection.begin()->second
                                                                                      : connecting.s_to_lanesection.rbegin()->second;
    if (connection.lane_links.empty())
    {
        bool saw_target_declaration = false;
        if (target_declares_compatible_connection(
                incoming, incoming_lanesec, incoming_orientation,
                connecting, connecting_lanesec, connecting_orientation,
                saw_target_declaration))
            return true;
        return !saw_target_declaration &&
               state_is_drivable(incoming, incoming_orientation) &&
               state_is_drivable(connecting, connecting_orientation);
    }

    for (const odr::JunctionLaneLink& lane_link : connection.lane_links)
    {
        const auto incoming_lane = incoming_lanesec.id_to_lane.find(lane_link.from);
        const auto connecting_lane = connecting_lanesec.id_to_lane.find(lane_link.to);
        if (incoming_lane != incoming_lanesec.id_to_lane.end() && connecting_lane != connecting_lanesec.id_to_lane.end() &&
            lane_matches_orientation(incoming, incoming_lane->second, incoming_orientation) &&
            lane_matches_orientation(connecting, connecting_lane->second, connecting_orientation) &&
            target_reciprocal_allows(connecting_lane->second,
                                     connecting_orientation,
                                     incoming_lane->second.id))
            return true;
    }
    return false;
}

Graph build_directional_graph(const odr::OpenDriveMap& map,
                              const std::vector<const odr::Road*>& roads,
                              const std::unordered_map<std::string, int>& road_id_to_index,
                              std::vector<bool>& state_drivable)
{
    Graph graph(roads.size() * 2);
    state_drivable.assign(roads.size() * 2, false);
    for (std::size_t road_index = 0; road_index < roads.size(); ++road_index)
    {
        for (const int orientation : {kForward, kBackward})
            state_drivable[road_index * 2 + static_cast<std::size_t>(orientation)] = state_is_drivable(*roads[road_index], orientation);
    }

    for (std::size_t road_index = 0; road_index < roads.size(); ++road_index)
    {
        const odr::Road& road = *roads[road_index];
        for (const int orientation : {kForward, kBackward})
        {
            const int from = static_cast<int>(road_index * 2 + static_cast<std::size_t>(orientation));
            if (!state_drivable[static_cast<std::size_t>(from)])
                continue;

            const odr::RoadLink& link = orientation == kForward ? road.successor : road.predecessor;
            if (link.type == odr::RoadLink::Type_Road)
            {
                const auto target_index = road_id_to_index.find(link.id);
                if (target_index == road_id_to_index.end())
                    continue;
                const odr::Road& target = *roads[static_cast<std::size_t>(target_index->second)];
                int target_orientation = kForward;
                if (!resolve_target_orientation(road, target, link, target_orientation))
                    continue;
                const int to = target_index->second * 2 + target_orientation;
                if (state_drivable[static_cast<std::size_t>(to)] &&
                    direct_lane_connection_exists(road, orientation, target, target_orientation))
                    graph.add_edge(from, to, road.length);
            }
            else if (link.type == odr::RoadLink::Type_Junction)
            {
                const auto junction = map.id_to_junction.find(link.id);
                if (junction == map.id_to_junction.end())
                    continue;
                for (const auto& id_connection : junction->second.id_to_connection)
                {
                    const odr::JunctionConnection& connection = id_connection.second;
                    if (connection.incoming_road != road.id)
                        continue;
                    const auto target_index = road_id_to_index.find(connection.connecting_road);
                    if (target_index == road_id_to_index.end())
                        continue;

                    int target_orientation = kForward;
                    if (connection.contact_point == odr::JunctionConnection::ContactPoint_End)
                        target_orientation = kBackward;
                    else if (connection.contact_point != odr::JunctionConnection::ContactPoint_Start)
                        continue;

                    const int to = target_index->second * 2 + target_orientation;
                    const odr::Road& target = *roads[static_cast<std::size_t>(target_index->second)];
                    if (state_drivable[static_cast<std::size_t>(to)] &&
                        junction_lane_connection_exists(road, orientation, target, target_orientation, connection))
                        graph.add_edge(from, to, road.length);
                }
            }
        }
    }
    return graph;
}

odr::Vec3D state_entry_point(const std::vector<const odr::Road*>& roads, const int state_node)
{
    const odr::Road& road = *roads[static_cast<std::size_t>(state_node / 2)];
    const double s = state_node % 2 == kForward ? 0.0 : road.length;
    return road.get_xyz(s, 0.0, 0.0);
}

double partial_to_exit(const odr::Road& road, const int orientation, const double start_s)
{
    return orientation == kForward ? std::max(0.0, road.length - start_s) : std::max(0.0, start_s);
}

double partial_from_entry(const odr::Road& road, const int orientation, const double goal_s)
{
    return orientation == kForward ? std::max(0.0, goal_s) : std::max(0.0, road.length - goal_s);
}

SearchResult a_star(const Graph& graph,
                    const std::vector<const odr::Road*>& roads,
                    const int start,
                    const int goal,
                    const RoadMatch& start_match,
                    const RoadMatch& goal_match,
                    const Point& start_point)
{
    SearchResult result;
    const int start_orientation = start % 2;
    const int goal_orientation = goal % 2;
    const odr::Road& start_road = *roads[static_cast<std::size_t>(start / 2)];
    const odr::Road& goal_road = *roads[static_cast<std::size_t>(goal / 2)];

    if (start == goal)
    {
        const double direct = start_orientation == kForward ? goal_match.s - start_match.s : start_match.s - goal_match.s;
        if (direct >= -1e-6)
        {
            result.nodes = {start};
            result.cost = std::max(0.0, direct);
            return result;
        }
    }

    const std::size_t node_count = graph.size();
    if (node_count == 0)
        return result;

    const odr::Vec3D goal_entry = state_entry_point(roads, goal);
    double heuristic_scale = 1.0;
    for (std::size_t node = 0; node < node_count; ++node)
    {
        const odr::Vec3D from_entry = state_entry_point(roads, static_cast<int>(node));
        for (const Edge& edge : graph.neighbors(static_cast<int>(node)))
        {
            const double chord = planar_distance(from_entry, state_entry_point(roads, edge.to));
            if (chord > 1e-9)
                heuristic_scale = std::min(heuristic_scale, edge.cost / chord);
        }
    }
    const double start_edge_cost = partial_to_exit(start_road, start_orientation, start_match.s);
    const odr::Vec3D start_xyz{start_point.x, start_point.y, start_point.z};
    for (const Edge& edge : graph.neighbors(start))
    {
        const double chord = planar_distance(start_xyz, state_entry_point(roads, edge.to));
        if (chord > 1e-9)
            heuristic_scale = std::min(heuristic_scale, start_edge_cost / chord);
    }
    heuristic_scale = std::max(0.0, std::min(1.0, heuristic_scale));

    struct QueueEntry
    {
        double f;
        double g;
        int expanded_state;
    };
    struct LowestFirst
    {
        bool operator()(const QueueEntry& lhs, const QueueEntry& rhs) const
        {
            if (lhs.f != rhs.f)
                return lhs.f > rhs.f;
            if (lhs.g != rhs.g)
                return lhs.g > rhs.g;
            return lhs.expanded_state > rhs.expanded_state;
        }
    };

    // Layer 0 contains only the initial state. Layer 1 records that at least
    // one road transition occurred, allowing a legal loop back to the same
    // oriented road when the goal lies behind the start.
    const std::size_t expanded_count = node_count * 2;
    std::vector<double> distance(expanded_count, std::numeric_limits<double>::infinity());
    std::vector<int> previous(expanded_count, -1);
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, LowestFirst> open;

    const auto heuristic = [&](const int expanded_state) {
        const bool travelled = expanded_state >= static_cast<int>(node_count);
        const int node = travelled ? expanded_state - static_cast<int>(node_count) : expanded_state;
        const odr::Vec3D location = travelled ? state_entry_point(roads, node) : start_xyz;
        return heuristic_scale * planar_distance(location, goal_entry);
    };

    distance[static_cast<std::size_t>(start)] = 0.0;
    open.push({heuristic(start), 0.0, start});
    int reached = -1;
    while (!open.empty())
    {
        const QueueEntry current = open.top();
        open.pop();
        if (current.g > distance[static_cast<std::size_t>(current.expanded_state)])
            continue;

        const bool travelled = current.expanded_state >= static_cast<int>(node_count);
        const int node = travelled ? current.expanded_state - static_cast<int>(node_count) : current.expanded_state;
        if (travelled && node == goal)
        {
            reached = current.expanded_state;
            break;
        }

        for (const Edge& edge : graph.neighbors(node))
        {
            const int next = static_cast<int>(node_count) + edge.to;
            const double traversal_cost = travelled ? edge.cost : start_edge_cost;
            const double candidate = current.g + traversal_cost;
            if (candidate + kComparisonTolerance >= distance[static_cast<std::size_t>(next)])
                continue;
            distance[static_cast<std::size_t>(next)] = candidate;
            previous[static_cast<std::size_t>(next)] = current.expanded_state;
            open.push({candidate + heuristic(next), candidate, next});
        }
    }

    if (reached < 0)
        return result;

    std::vector<int> expanded_path;
    for (int current = reached; current >= 0; current = previous[static_cast<std::size_t>(current)])
        expanded_path.push_back(current);
    std::reverse(expanded_path.begin(), expanded_path.end());
    for (const int expanded_state : expanded_path)
    {
        const int node = expanded_state >= static_cast<int>(node_count) ? expanded_state - static_cast<int>(node_count) : expanded_state;
        if (result.nodes.empty() || result.nodes.back() != node)
            result.nodes.push_back(node);
    }
    result.cost = distance[static_cast<std::size_t>(reached)] + partial_from_entry(goal_road, goal_orientation, goal_match.s);
    return result;
}

std::vector<int> matching_orientations(const RoadMatch& match,
                                       const std::vector<bool>& state_drivable,
                                       const std::size_t road_index)
{
    std::vector<int> orientations;
    const double best = std::min(match.orientation_distance_sq[kForward], match.orientation_distance_sq[kBackward]);
    const double tolerance_sq = kOrientationMatchTolerance * kOrientationMatchTolerance;
    for (const int orientation : {kForward, kBackward})
    {
        const std::size_t state = road_index * 2 + static_cast<std::size_t>(orientation);
        if (state < state_drivable.size() && state_drivable[state] && std::isfinite(match.orientation_distance_sq[orientation]) &&
            match.orientation_distance_sq[orientation] <= best + tolerance_sq)
            orientations.push_back(orientation);
    }
    if (!orientations.empty())
        return orientations;

    // Matching can land just outside the outer border; retain a routeable
    // fallback in increasing preference-distance order.
    for (const int orientation : {kForward, kBackward})
    {
        const std::size_t state = road_index * 2 + static_cast<std::size_t>(orientation);
        if (state < state_drivable.size() && state_drivable[state] && std::isfinite(match.orientation_distance_sq[orientation]))
            orientations.push_back(orientation);
    }
    std::sort(orientations.begin(), orientations.end(), [&](const int lhs, const int rhs) {
        return match.orientation_distance_sq[lhs] < match.orientation_distance_sq[rhs];
    });
    return orientations;
}

bool parse_numeric_road_id(const std::string& road_id, int& value)
{
    try
    {
        std::size_t consumed = 0;
        const long long parsed = std::stoll(road_id, &consumed, 10);
        if (consumed != road_id.size() || parsed < std::numeric_limits<int>::min() || parsed > std::numeric_limits<int>::max())
            return false;
        value = static_cast<int>(parsed);
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

std::vector<const odr::Road*> road_views(const odr::OpenDriveMap& map)
{
    std::vector<const odr::Road*> roads;
    roads.reserve(map.id_to_road.size());
    for (const auto& id_road : map.id_to_road)
        roads.push_back(&id_road.second);
    return roads;
}

STCoordinate to_st_coordinate(const RoadMatch& match, const std::vector<const odr::Road*>& roads)
{
    STCoordinate coordinate;
    if (match.road_index < 0 || static_cast<std::size_t>(match.road_index) >= roads.size())
        return coordinate;
    parse_numeric_road_id(roads[static_cast<std::size_t>(match.road_index)]->id, coordinate.id);
    coordinate.s = match.s;
    coordinate.t = match.t;
    return coordinate;
}

} // namespace

double calculateDistance(const Point& p1, const Point& p2)
{
    const double dx = p1.x - p2.x;
    const double dy = p1.y - p2.y;
    const double dz = p1.z - p2.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

int findClosestNode(const std::vector<Road>& roads, const Point& point, const std::string& filename)
{
    try
    {
        const odr::OpenDriveMap map(filename);
        const std::vector<const odr::Road*> parsed_roads = road_views(map);
        if (!map.is_valid())
            return -1;
        const RoadMatch match =
            match_position(parsed_roads, point, kDefaultMaximumMatchDistance);
        if (match.road_index < 0)
            return -1;
        const std::string& matched_id = parsed_roads[static_cast<std::size_t>(match.road_index)]->id;
        for (std::size_t index = 0; index < roads.size(); ++index)
        {
            if (roads[index].roadId == matched_id)
                return static_cast<int>(index);
        }
    }
    catch (const std::exception& error)
    {
        std::cerr << "OpenDRIVE coordinate matching failed: " << error.what() << '\n';
    }
    return -1;
}

STCoordinate findClosestSTNode(const std::vector<Road>&, const Point& point, const std::string& filename)
{
    try
    {
        const odr::OpenDriveMap map(filename);
        if (!map.is_valid())
            return {};
        const std::vector<const odr::Road*> roads = road_views(map);
        return to_st_coordinate(
            match_position(roads, point, kDefaultMaximumMatchDistance), roads);
    }
    catch (const std::exception& error)
    {
        std::cerr << "OpenDRIVE ST matching failed: " << error.what() << '\n';
        return {};
    }
}

std::vector<RouteRoad> FindRouteDetailed(const std::string& filename,
                                         const double start_x,
                                         const double start_y,
                                         const double goal_x,
                                         const double goal_y,
                                         STCoordinate* matched_start,
                                         STCoordinate* matched_goal)
{
    return FindRouteDetailed(filename, start_x, start_y, goal_x, goal_y,
                             RouteSearchOptions{}, matched_start, matched_goal);
}

std::vector<RouteRoad> FindRouteDetailed(const std::string& filename,
                                         const double start_x,
                                         const double start_y,
                                         const double goal_x,
                                         const double goal_y,
                                         const RouteSearchOptions& options,
                                         STCoordinate* matched_start,
                                         STCoordinate* matched_goal)
{
    std::vector<RouteRoad> output;
    try
    {
        const odr::OpenDriveMap map(filename);
        if (!map.is_valid())
        {
            std::cerr << "Cannot route on invalid OpenDRIVE map: "
                      << map.get_parse_error() << '\n';
            return output;
        }
        if (!std::isfinite(options.maximum_match_distance) ||
            options.maximum_match_distance <= 0.0)
            throw std::invalid_argument(
                "RouteSearchOptions.maximum_match_distance must be finite and positive");
        const std::vector<const odr::Road*> roads = road_views(map);
        if (roads.empty())
            return output;

        std::unordered_map<std::string, int> road_id_to_index;
        road_id_to_index.reserve(roads.size());
        for (std::size_t index = 0; index < roads.size(); ++index)
            road_id_to_index.emplace(roads[index]->id, static_cast<int>(index));

        const Point start_point(start_x, start_y, 0.0);
        const Point goal_point(goal_x, goal_y, 0.0);
        const RoadMatch start_match =
            match_position(roads, start_point, options.maximum_match_distance);
        const RoadMatch goal_match =
            match_position(roads, goal_point, options.maximum_match_distance);
        if (start_match.road_index < 0 || goal_match.road_index < 0)
        {
            std::cerr << "No drivable OpenDRIVE lane matches the start or goal coordinate.\n";
            return output;
        }

        if (matched_start != nullptr)
            *matched_start = to_st_coordinate(start_match, roads);
        if (matched_goal != nullptr)
            *matched_goal = to_st_coordinate(goal_match, roads);

        std::vector<bool> state_drivable;
        const Graph graph = build_directional_graph(map, roads, road_id_to_index, state_drivable);
        const std::vector<int> start_orientations =
            matching_orientations(start_match, state_drivable, static_cast<std::size_t>(start_match.road_index));
        const std::vector<int> goal_orientations =
            matching_orientations(goal_match, state_drivable, static_cast<std::size_t>(goal_match.road_index));

        SearchResult best;
        for (const int start_orientation : start_orientations)
        {
            for (const int goal_orientation : goal_orientations)
            {
                const int start = start_match.road_index * 2 + start_orientation;
                const int goal = goal_match.road_index * 2 + goal_orientation;
                const SearchResult candidate = a_star(graph, roads, start, goal, start_match, goal_match, start_point);
                if (candidate.cost + kComparisonTolerance < best.cost)
                    best = candidate;
            }
        }

        if (best.nodes.empty())
            return output;

        output.reserve(best.nodes.size());
        for (const int node : best.nodes)
        {
            output.push_back({roads[static_cast<std::size_t>(node / 2)]->id, node % 2 == kForward});
        }
    }
    catch (const std::exception& error)
    {
        std::cerr << "OpenDRIVE route search failed: " << error.what() << '\n';
        return {};
    }
    return output;
}

std::map<int, int> FindRoute(const std::string& filename,
                             const double start_x,
                             const double start_y,
                             const double goal_x,
                             const double goal_y)
{
    const std::vector<RouteRoad> detailed_route =
        FindRouteDetailed(filename, start_x, start_y, goal_x, goal_y, &startST_global, &goalST_global);
    std::map<int, int> output;
    for (std::size_t index = 0; index < detailed_route.size(); ++index)
    {
        int numeric_id = 0;
        if (!parse_numeric_road_id(detailed_route[index].road_id, numeric_id))
        {
            std::cerr << "FindRoute's legacy map<int,int> result cannot represent OpenDRIVE road id '" << detailed_route[index].road_id
                      << "'. Use FindRouteDetailed instead.\n";
            return {};
        }
        output[static_cast<int>(index)] = numeric_id;
    }
    return output;
}
