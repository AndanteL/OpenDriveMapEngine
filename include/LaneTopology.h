#pragma once

#include "Junction.h"
#include "Lane.h"
#include "Road.h"

#include <map>
#include <set>
#include <string>

namespace odr
{

// A physical connection at one endpoint of an OpenDRIVE lane. These relations
// follow reference-line s, not the legal driving direction. Routing applies
// road rule and lane direction only after this neutral topology is built.
struct LaneConnectionTarget
{
    LaneConnectionTarget(LaneKey lane, bool at_begin);

    LaneKey lane;
    bool at_begin = false;
};

struct LaneConnectionTargetLess
{
    bool operator()(const LaneConnectionTarget& lhs,
                    const LaneConnectionTarget& rhs) const
    {
        const LaneKeyLess less_lane;
        if (less_lane(lhs.lane, rhs.lane))
            return true;
        if (less_lane(rhs.lane, lhs.lane))
            return false;
        return lhs.at_begin < rhs.at_begin;
    }
};

using LaneConnectionSet = std::set<LaneConnectionTarget, LaneConnectionTargetLess>;
using LaneConnections = std::map<LaneKey, LaneConnectionSet, LaneKeyLess>;

struct LaneTopology
{
    LaneConnections begin_connections;
    LaneConnections end_connections;
};

bool HasPositiveLaneWidthAtEndpoint(const Road& road,
                                    const LaneSection& section,
                                    const Lane& lane,
                                    bool at_begin);

// Only mutually connected, non-zero-width endpoints are returned. The map is
// expected to have passed OpenDriveMap::is_valid(), which resolves every road,
// junction, contact-point and lane reference without guessing missing links.
LaneTopology BuildLaneTopology(
    const std::map<std::string, Road>& roads,
    const std::map<std::string, Junction>& junctions);

} // namespace odr
