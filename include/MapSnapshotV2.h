#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace odr
{
class OpenDriveMap;
}

namespace newmap
{
namespace v2
{

constexpr char kSnapshotMagic[8] = {'N', 'W', 'M', 'A', 'P', 'V', '2', '\0'};
constexpr std::uint32_t kSnapshotVersion = 2U;
constexpr std::uint32_t kSnapshotFlagRoute = 1U;

#pragma pack(push, 1)

struct StringRef
{
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
};

struct PointRecord
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double s = 0.0;
    double t = 0.0;
};

struct WidthRecord
{
    double s0 = 0.0;
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
    double d = 0.0;
};

struct RoadRecord
{
    StringRef id;
    StringRef name;
    StringRef junction;
    double    length = 0.0;
    std::uint32_t first_section = 0;
    std::uint32_t section_count = 0;
    std::uint32_t first_reference_point = 0;
    std::uint32_t reference_point_count = 0;
};

struct LaneSectionRecord
{
    std::uint32_t road_index = 0;
    double        s0 = 0.0;
    double        end_s = 0.0;
    std::uint32_t first_lane = 0;
    std::uint32_t lane_count = 0;
};

struct LaneRecord
{
    std::uint32_t road_index = 0;
    std::uint32_t section_index = 0;
    std::int32_t  id = 0;
    double        speed_kmh = 0.0;
    StringRef     type;
    std::uint32_t width_source = 0; // 0 none, 1 width polynomial, 2 absolute border
    std::uint32_t first_width = 0;
    std::uint32_t width_count = 0;
    std::uint32_t first_center_point = 0;
    std::uint32_t center_point_count = 0;
    std::uint32_t first_border_point = 0;
    std::uint32_t border_point_count = 0;
    std::uint32_t first_road_mark = 0;
    std::uint32_t road_mark_count = 0;
    std::uint32_t first_logic_point = 0;
    std::uint32_t logic_point_count = 0;
};

struct RoadMarkRecord
{
    std::uint32_t lane_index = 0;
    double        s0 = 0.0;
    double        s1 = 0.0;
    double        width = 0.0;
    double        height = 0.0;
    StringRef     type;
    StringRef     color;
    StringRef     material;
    StringRef     weight;
    StringRef     lane_change;
    std::uint32_t first_point = 0;
    std::uint32_t point_count = 0;
};

struct ReferencePointRecord
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double s = 0.0;
    double yaw = 0.0;
};

struct LinkRecord
{
    std::uint32_t from_lane = 0;
    std::uint32_t to_lane = 0;
    double        weight = 0.0;
    std::uint8_t  from_at_begin = 0;
    std::uint8_t  to_at_begin = 0;
    std::uint8_t  directed = 0;
    std::uint8_t  reserved = 0;
};

struct SignalRecord
{
    std::uint32_t road_index = 0;
    StringRef     id;
    StringRef     name;
    StringRef     country;
    StringRef     type;
    StringRef     subtype;
    StringRef     unit;
    StringRef     text;
    StringRef     orientation;
    double        s0 = 0.0;
    double        t0 = 0.0;
    double        z_offset = 0.0;
    double        value = 0.0;
    double        height = 0.0;
    double        width = 0.0;
    double        h_offset = 0.0;
    double        pitch = 0.0;
    double        roll = 0.0;
    std::uint8_t  is_dynamic = 0;
    std::uint8_t  reserved[3]{};
    std::uint32_t first_lane_ref = 0;
    std::uint32_t lane_ref_count = 0;
};

struct LaneRefRecord
{
    std::uint32_t lane_index = 0;
};

struct ObjectRecord
{
    std::uint32_t road_index = 0;
    StringRef     id;
    StringRef     type;
    StringRef     name;
    StringRef     orientation;
    StringRef     subtype;
    double        s0 = 0.0;
    double        t0 = 0.0;
    double        z0 = 0.0;
    double        length = 0.0;
    double        valid_length = 0.0;
    double        width = 0.0;
    double        radius = 0.0;
    double        height = 0.0;
    double        hdg = 0.0;
    double        pitch = 0.0;
    double        roll = 0.0;
    std::uint8_t  is_dynamic = 0;
    std::uint8_t  reserved[3]{};
    std::uint32_t first_outline = 0;
    std::uint32_t outline_count = 0;
    std::uint32_t first_repeat = 0;
    std::uint32_t repeat_count = 0;
    std::uint32_t first_lane_ref = 0;
    std::uint32_t lane_ref_count = 0;
};

struct ObjectCornerRecord
{
    double        x = 0.0;
    double        y = 0.0;
    double        z = 0.0;
    double        height = 0.0;
    std::int32_t  id = 0;
    std::int32_t  type = 0;
};

struct ObjectRepeatRecord
{
    double s0 = 0.0;
    double length = 0.0;
    double distance = 0.0;
    double t_start = 0.0;
    double t_end = 0.0;
    double width_start = 0.0;
    double width_end = 0.0;
    double height_start = 0.0;
    double height_end = 0.0;
    double z_offset_start = 0.0;
    double z_offset_end = 0.0;
};

struct RouteRecord
{
    std::uint32_t road_index = 0;
    std::uint8_t  increasing_s = 0;
    std::uint8_t  reserved[3]{};
};

struct SnapshotHeader
{
    char          magic[8]{};
    std::uint32_t version = 0;
    std::uint32_t header_size = 0;
    std::uint64_t total_size = 0;
    std::uint32_t section_count = 0;
    std::uint32_t flags = 0;
    std::int32_t  start_road_index = -1;
    std::int32_t  goal_road_index = -1;
    double        start_s = 0.0;
    double        start_t = 0.0;
    double        goal_s = 0.0;
    double        goal_t = 0.0;
    std::uint32_t road_count = 0;
    std::uint32_t route_count = 0;
    std::uint8_t  reserved[16]{};
};

struct SectionEntry
{
    std::uint32_t id = 0;
    std::uint32_t reserved = 0;
    std::uint64_t record_size = 0;
    std::uint64_t count = 0;
    std::uint64_t offset = 0;
    std::uint64_t bytes = 0;
};

#pragma pack(pop)

static_assert(sizeof(StringRef) == 16, "V2 StringRef ABI changed");
static_assert(sizeof(PointRecord) == 40, "V2 PointRecord ABI changed");
static_assert(sizeof(WidthRecord) == 40, "V2 WidthRecord ABI changed");
static_assert(sizeof(RoadRecord) == 72, "V2 RoadRecord ABI changed");
static_assert(sizeof(LaneSectionRecord) == 28, "V2 LaneSectionRecord ABI changed");
static_assert(sizeof(LaneRecord) == 80, "V2 LaneRecord ABI changed");
static_assert(sizeof(RoadMarkRecord) == 124, "V2 RoadMarkRecord ABI changed");
static_assert(sizeof(ReferencePointRecord) == 40, "V2 ReferencePointRecord ABI changed");
static_assert(sizeof(LinkRecord) == 20, "V2 LinkRecord ABI changed");
static_assert(sizeof(SignalRecord) == 216, "V2 SignalRecord ABI changed");
static_assert(sizeof(LaneRefRecord) == 4, "V2 LaneRefRecord ABI changed");
static_assert(sizeof(ObjectRecord) == 200, "V2 ObjectRecord ABI changed");
static_assert(sizeof(ObjectCornerRecord) == 40, "V2 ObjectCornerRecord ABI changed");
static_assert(sizeof(ObjectRepeatRecord) == 88, "V2 ObjectRepeatRecord ABI changed");
static_assert(sizeof(RouteRecord) == 8, "V2 RouteRecord ABI changed");
static_assert(sizeof(SnapshotHeader) == 96, "V2 SnapshotHeader ABI changed");
static_assert(sizeof(SectionEntry) == 40, "V2 SectionEntry ABI changed");

enum class SectionId : std::uint32_t
{
    Strings = 1,
    Roads,
    LaneSections,
    Lanes,
    Widths,
    LanePoints,
    BorderPoints,
    RoadMarks,
    RoadMarkPoints,
    ReferencePoints,
    LogicPoints,
    LaneLinks,
    RoutingEdges,
    Signals,
    SignalLanes,
    Objects,
    ObjectCorners,
    ObjectRepeats,
    Route,
    Count
};

constexpr std::size_t kSectionCount = static_cast<std::size_t>(SectionId::Count) - 1U;

struct BuildOptions
{
    double point_spacing_m = 1.0;
    double geometry_tolerance_m = 0.2;
    std::size_t max_points_per_lane = 1000000U;
};

struct RouteInput
{
    std::string road_id;
    bool        increasing_s = true;
};

class MapSnapshotV2
{
public:
    MapSnapshotV2() = default;

    bool Build(const odr::OpenDriveMap& map,
               const BuildOptions& options = BuildOptions(),
               std::string* error = nullptr);
    bool SetRoute(const std::vector<RouteInput>& route,
                  const std::string& start_road_id,
                  double start_s,
                  double start_t,
                  const std::string& goal_road_id,
                  double goal_s,
                  double goal_t,
                  std::string* error = nullptr);
    void ClearRoute();

    bool Validate(std::string* error = nullptr) const;
    std::vector<std::uint8_t> Serialize(std::string* error = nullptr) const;
    static bool Deserialize(const std::uint8_t* data,
                            std::size_t size,
                            MapSnapshotV2* snapshot,
                            std::string* error = nullptr);

    std::vector<RoadRecord>          roads;
    std::vector<LaneSectionRecord>   lane_sections;
    std::vector<LaneRecord>          lanes;
    std::vector<WidthRecord>         widths;
    std::vector<PointRecord>         lane_points;
    std::vector<PointRecord>         border_points;
    std::vector<RoadMarkRecord>      road_marks;
    std::vector<PointRecord>         road_mark_points;
    std::vector<ReferencePointRecord> reference_points;
    std::vector<PointRecord>         logic_points;
    std::vector<LinkRecord>          lane_links;
    std::vector<LinkRecord>          routing_edges;
    std::vector<SignalRecord>        signals;
    std::vector<LaneRefRecord>       signal_lanes;
    std::vector<ObjectRecord>        objects;
    std::vector<ObjectCornerRecord>  object_corners;
    std::vector<ObjectRepeatRecord>  object_repeats;
    std::vector<RouteRecord>         route;
    std::vector<std::uint8_t>        string_data;

    bool          has_route = false;
    std::int32_t  start_road_index = -1;
    std::int32_t  goal_road_index = -1;
    double        start_s = 0.0;
    double        start_t = 0.0;
    double        goal_s = 0.0;
    double        goal_t = 0.0;

private:
    StringRef Intern(const std::string& value);
};

std::size_t SectionIndex(SectionId id);
const char* SectionName(SectionId id);

} // namespace v2
} // namespace newmap
