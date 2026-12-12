// Targeted container/per-section corruption tests and deterministic mutation
// fuzzing for MapSnapshotV2::Deserialize and MapSnapshotV2::Validate.

#include "MapSnapshotV2.h"
#include "OpenDriveMap.h"
#include "TestSupport.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace
{
using namespace newmap::v2;

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

SnapshotHeader ReadHeader(const std::vector<std::uint8_t>& bytes)
{
    REQUIRE(bytes.size() >= sizeof(SnapshotHeader));
    SnapshotHeader header;
    std::memcpy(&header, bytes.data(), sizeof(header));
    return header;
}

void WriteHeader(std::vector<std::uint8_t>* bytes, const SnapshotHeader& header)
{
    REQUIRE(bytes->size() >= sizeof(SnapshotHeader));
    std::memcpy(bytes->data(), &header, sizeof(header));
}

SectionEntry ReadSectionEntry(const std::vector<std::uint8_t>& bytes, const SectionId id)
{
    const std::size_t pos = sizeof(SnapshotHeader) + SectionIndex(id) * sizeof(SectionEntry);
    REQUIRE(bytes.size() >= pos + sizeof(SectionEntry));
    SectionEntry entry;
    std::memcpy(&entry, bytes.data() + pos, sizeof(entry));
    return entry;
}

void WriteSectionEntry(std::vector<std::uint8_t>* bytes,
                       const SectionId id,
                       const SectionEntry& entry)
{
    const std::size_t pos = sizeof(SnapshotHeader) + SectionIndex(id) * sizeof(SectionEntry);
    REQUIRE(bytes->size() >= pos + sizeof(SectionEntry));
    std::memcpy(bytes->data() + pos, &entry, sizeof(entry));
}

// Serialises `snapshot` WITHOUT calling Validate(), so we can craft wire
// payloads containing corrupt section records and verify that Deserialize()
// rejects them cleanly and leaves the output snapshot empty.
std::vector<std::uint8_t> RawSerializeUnchecked(const MapSnapshotV2& snapshot)
{
    std::array<SectionEntry, kSectionCount> entries{};
    std::size_t offset = sizeof(SnapshotHeader) + sizeof(SectionEntry) * kSectionCount;
    const auto add_sec = [&](const SectionId id, const std::size_t rec_size, const std::size_t count) {
        SectionEntry& e = entries[SectionIndex(id)];
        e.id = static_cast<std::uint32_t>(id);
        e.record_size = rec_size;
        e.count = count;
        e.offset = offset;
        e.bytes = rec_size * count;
        offset += static_cast<std::size_t>(e.bytes);
    };

    add_sec(SectionId::Strings, 1U, snapshot.string_data.size());
    add_sec(SectionId::Roads, sizeof(RoadRecord), snapshot.roads.size());
    add_sec(SectionId::LaneSections, sizeof(LaneSectionRecord), snapshot.lane_sections.size());
    add_sec(SectionId::Lanes, sizeof(LaneRecord), snapshot.lanes.size());
    add_sec(SectionId::Widths, sizeof(WidthRecord), snapshot.widths.size());
    add_sec(SectionId::LanePoints, sizeof(PointRecord), snapshot.lane_points.size());
    add_sec(SectionId::BorderPoints, sizeof(PointRecord), snapshot.border_points.size());
    add_sec(SectionId::RoadMarks, sizeof(RoadMarkRecord), snapshot.road_marks.size());
    add_sec(SectionId::RoadMarkPoints, sizeof(PointRecord), snapshot.road_mark_points.size());
    add_sec(SectionId::ReferencePoints, sizeof(ReferencePointRecord), snapshot.reference_points.size());
    add_sec(SectionId::LogicPoints, sizeof(PointRecord), snapshot.logic_points.size());
    add_sec(SectionId::LaneLinks, sizeof(LinkRecord), snapshot.lane_links.size());
    add_sec(SectionId::RoutingEdges, sizeof(LinkRecord), snapshot.routing_edges.size());
    add_sec(SectionId::Signals, sizeof(SignalRecord), snapshot.signals.size());
    add_sec(SectionId::SignalLanes, sizeof(LaneRefRecord), snapshot.signal_lanes.size());
    add_sec(SectionId::Objects, sizeof(ObjectRecord), snapshot.objects.size());
    add_sec(SectionId::ObjectCorners, sizeof(ObjectCornerRecord), snapshot.object_corners.size());
    add_sec(SectionId::ObjectRepeats, sizeof(ObjectRepeatRecord), snapshot.object_repeats.size());
    add_sec(SectionId::Route, sizeof(RouteRecord), snapshot.route.size());

    std::vector<std::uint8_t> out(offset, 0U);
    SnapshotHeader header;
    std::memcpy(header.magic, kSnapshotMagic, sizeof(kSnapshotMagic));
    header.version = kSnapshotVersion;
    header.header_size = sizeof(SnapshotHeader);
    header.total_size = offset;
    header.section_count = static_cast<std::uint32_t>(kSectionCount);
    header.flags = snapshot.has_route ? kSnapshotFlagRoute : 0U;
    header.start_road_index = snapshot.start_road_index;
    header.goal_road_index = snapshot.goal_road_index;
    header.start_s = snapshot.start_s;
    header.start_t = snapshot.start_t;
    header.goal_s = snapshot.goal_s;
    header.goal_t = snapshot.goal_t;
    header.road_count = static_cast<std::uint32_t>(snapshot.roads.size());
    header.route_count = static_cast<std::uint32_t>(snapshot.route.size());

    std::memcpy(out.data(), &header, sizeof(header));
    std::memcpy(out.data() + sizeof(header), entries.data(), sizeof(entries));

    const auto copy_vec = [&](const SectionId id, const auto& vec) {
        if (!vec.empty())
            std::memcpy(out.data() + entries[SectionIndex(id)].offset, vec.data(),
                        static_cast<std::size_t>(entries[SectionIndex(id)].bytes));
    };
    copy_vec(SectionId::Strings, snapshot.string_data);
    copy_vec(SectionId::Roads, snapshot.roads);
    copy_vec(SectionId::LaneSections, snapshot.lane_sections);
    copy_vec(SectionId::Lanes, snapshot.lanes);
    copy_vec(SectionId::Widths, snapshot.widths);
    copy_vec(SectionId::LanePoints, snapshot.lane_points);
    copy_vec(SectionId::BorderPoints, snapshot.border_points);
    copy_vec(SectionId::RoadMarks, snapshot.road_marks);
    copy_vec(SectionId::RoadMarkPoints, snapshot.road_mark_points);
    copy_vec(SectionId::ReferencePoints, snapshot.reference_points);
    copy_vec(SectionId::LogicPoints, snapshot.logic_points);
    copy_vec(SectionId::LaneLinks, snapshot.lane_links);
    copy_vec(SectionId::RoutingEdges, snapshot.routing_edges);
    copy_vec(SectionId::Signals, snapshot.signals);
    copy_vec(SectionId::SignalLanes, snapshot.signal_lanes);
    copy_vec(SectionId::Objects, snapshot.objects);
    copy_vec(SectionId::ObjectCorners, snapshot.object_corners);
    copy_vec(SectionId::ObjectRepeats, snapshot.object_repeats);
    copy_vec(SectionId::Route, snapshot.route);
    return out;
}

void ExpectRejectedBytes(const std::uint8_t* data, const std::size_t size, const char* label)
{
    // Pre-populate `out` so we also verify atomic reset on failure.
    MapSnapshotV2 out;
    out.roads.emplace_back();
    out.has_route = true;
    std::string error;
    const bool accepted = MapSnapshotV2::Deserialize(data, size, &out, &error);
    CHECK(!accepted);
    if (accepted)
        std::cerr << "  unexpectedly accepted corrupt case: " << label << '\n';
    CHECK(!error.empty());
    CHECK(out.roads.empty());
    CHECK(!out.has_route);
}

void ExpectRejectedSnapshot(const MapSnapshotV2& corrupt, const char* label)
{
    std::string validate_error;
    CHECK(!corrupt.Validate(&validate_error));
    CHECK(!validate_error.empty());
    std::string serialize_error;
    CHECK(corrupt.Serialize(&serialize_error).empty());

    const std::vector<std::uint8_t> raw = RawSerializeUnchecked(corrupt);
    ExpectRejectedBytes(raw.data(), raw.size(), label);
}

// Build a rich valid baseline snapshot containing every one of the 19 sections
// populated (strings, roads, sections, lanes, widths, points, roadmarks, links,
// routing edges, signals, signal_lanes, objects, corners, repeats, route).
MapSnapshotV2 BuildFullBaseline(const std::string& root)
{
    odr::OpenDriveMap map(root + "/tests/data/v2_object_signal.xodr");
    REQUIRE(map.is_valid());
    MapSnapshotV2 snapshot;
    std::string error;
    REQUIRE(snapshot.Build(map, BuildOptions(), &error));

    // Ensure LaneLinks and RoutingEdges are also populated so every section 1..19
    // has at least one record.
    if (snapshot.road_marks.empty())
    {
        REQUIRE(!snapshot.lanes.empty());
        REQUIRE(!snapshot.lane_sections.empty());
        RoadMarkRecord mark;
        mark.lane_index = 0U;
        mark.s0 = snapshot.lane_sections[0].s0;
        mark.s1 = snapshot.lane_sections[0].end_s;
        mark.width = 0.15;
        mark.height = 0.02;
        mark.type = StringRef{0U, 0U};
        mark.color = StringRef{0U, 0U};
        mark.material = StringRef{0U, 0U};
        mark.weight = StringRef{0U, 0U};
        mark.lane_change = StringRef{0U, 0U};
        mark.first_point = static_cast<std::uint32_t>(snapshot.road_mark_points.size());
        mark.point_count = 1U;
        snapshot.road_mark_points.push_back(PointRecord{0.0, 0.0, 0.0, mark.s0, 0.0});
        snapshot.lanes[0].first_road_mark = static_cast<std::uint32_t>(snapshot.road_marks.size());
        snapshot.lanes[0].road_mark_count = 1U;
        snapshot.road_marks.push_back(mark);
    }
    if (snapshot.lane_links.empty())
    {
        REQUIRE(!snapshot.lanes.empty());
        LinkRecord link;
        link.from_lane = 0U;
        link.to_lane = 0U;
        link.weight = 1.0;
        link.from_at_begin = 0U;
        link.to_at_begin = 1U;
        link.directed = 0U;
        snapshot.lane_links.push_back(link);
    }
    if (snapshot.routing_edges.empty())
    {
        LinkRecord edge;
        edge.from_lane = 0U;
        edge.to_lane = 0U;
        edge.weight = 1.0;
        edge.directed = 1U;
        snapshot.routing_edges.push_back(edge);
    }

    const RoadRecord& first_road = snapshot.roads.front();
    const std::string road_id(
        reinterpret_cast<const char*>(snapshot.string_data.data() + first_road.id.offset),
        static_cast<std::size_t>(first_road.id.size));
    REQUIRE(snapshot.SetRoute({RouteInput{road_id, true}}, road_id, 1.0, -1.5,
                              road_id, 5.0, -1.5, &error));

    REQUIRE(!snapshot.string_data.empty());
    REQUIRE(!snapshot.roads.empty());
    REQUIRE(!snapshot.lane_sections.empty());
    REQUIRE(!snapshot.lanes.empty());
    REQUIRE(!snapshot.widths.empty());
    REQUIRE(!snapshot.lane_points.empty());
    REQUIRE(!snapshot.border_points.empty());
    REQUIRE(!snapshot.road_marks.empty());
    REQUIRE(!snapshot.road_mark_points.empty());
    REQUIRE(!snapshot.reference_points.empty());
    REQUIRE(!snapshot.logic_points.empty());
    REQUIRE(!snapshot.lane_links.empty());
    REQUIRE(!snapshot.routing_edges.empty());
    REQUIRE(!snapshot.signals.empty());
    REQUIRE(!snapshot.signal_lanes.empty());
    REQUIRE(!snapshot.objects.empty());
    REQUIRE(!snapshot.object_corners.empty());
    REQUIRE(!snapshot.object_repeats.empty());
    REQUIRE(!snapshot.route.empty());
    REQUIRE(snapshot.Validate(&error));
    return snapshot;
}

void TestHeaderAndSectionTableCorruption(const MapSnapshotV2& base)
{
    std::string error;
    const std::vector<std::uint8_t> valid = base.Serialize(&error);
    REQUIRE(!valid.empty());

    // Null output / null data / tiny sizes
    CHECK(!MapSnapshotV2::Deserialize(valid.data(), valid.size(), nullptr, &error));
    ExpectRejectedBytes(nullptr, 0U, "null data");
    ExpectRejectedBytes(nullptr, valid.size(), "null data nonzero size");
    ExpectRejectedBytes(valid.data(), 0U, "zero size");
    ExpectRejectedBytes(valid.data(), sizeof(SnapshotHeader) - 1U, "truncated header");
    ExpectRejectedBytes(valid.data(), sizeof(SnapshotHeader) + 10U, "truncated section table");
    ExpectRejectedBytes(valid.data(), valid.size() - 1U, "truncated payload by 1B");

    std::vector<std::uint8_t> trailing = valid;
    trailing.push_back(0U);
    ExpectRejectedBytes(trailing.data(), trailing.size(), "trailing byte without total_size update");
    SnapshotHeader th = ReadHeader(trailing);
    th.total_size = trailing.size();
    WriteHeader(&trailing, th);
    ExpectRejectedBytes(trailing.data(), trailing.size(), "trailing byte after last section");

    // Header field corruptions
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.magic[7] = 'X'; // non-NUL last magic byte
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "bad magic last byte");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.version = kSnapshotVersion + 1U;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "bad version");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.header_size = sizeof(SnapshotHeader) + 8U;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "bad header_size");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.section_count = static_cast<std::uint32_t>(kSectionCount - 1U);
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "wrong section_count");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.total_size = valid.size() + 8U;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "mismatched total_size");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.flags |= 0x80000000U;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "unknown header flag bit");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.road_count += 1U;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "header road_count mismatch");
    }
    {
        auto buf = valid;
        SnapshotHeader h = ReadHeader(buf);
        h.route_count += 1U;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "header route_count mismatch");
    }
    // Non-finite header ST even when has_route is false
    {
        MapSnapshotV2 no_route = base;
        no_route.ClearRoute();
        const auto clean = no_route.Serialize(&error);
        REQUIRE(!clean.empty());
        auto buf = clean;
        SnapshotHeader h = ReadHeader(buf);
        h.start_s = kNaN;
        WriteHeader(&buf, h);
        ExpectRejectedBytes(buf.data(), buf.size(), "NaN start_s without route");
    }

    // Per-section table corruption across ALL 19 sections (id, record_size,
    // count*record_size mismatch, count overflow, offset gap/overlap/OOB).
    for (std::uint32_t sec = 1U; sec <= static_cast<std::uint32_t>(kSectionCount); ++sec)
    {
        const SectionId id = static_cast<SectionId>(sec);
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.id = sec + 100U;
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "wrong section id");
        }
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.record_size += 1U;
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "wrong section record_size");
        }
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.record_size = 0U;
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "zero section record_size");
        }
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.count += 1U; // bytes unchanged -> count * record_size != bytes
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "count * record_size != bytes");
        }
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.count = std::numeric_limits<std::uint64_t>::max();
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "uint64 max section count");
        }
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.offset += 1U;
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "discontiguous section offset");
        }
        {
            auto buf = valid;
            SectionEntry e = ReadSectionEntry(buf, id);
            e.bytes = std::numeric_limits<std::uint64_t>::max();
            WriteSectionEntry(&buf, id, e);
            ExpectRejectedBytes(buf.data(), buf.size(), "uint64 max section bytes");
        }
    }
}

void TestEverySectionRecordCorruption(const MapSnapshotV2& base)
{
    const auto check_mut = [&](const char* label, std::function<void(MapSnapshotV2&)> mutate) {
        MapSnapshotV2 copy = base;
        mutate(copy);
        ExpectRejectedSnapshot(copy, label);
    };

    // Section 1: Strings (OOB offset, OOB size, offset + size uint64 overflow)
    check_mut("Strings OOB offset", [](MapSnapshotV2& s) {
        s.roads[0].id.offset = s.string_data.size() + 1U;
        s.roads[0].id.size = 0U;
    });
    check_mut("Strings offset+size overflow", [](MapSnapshotV2& s) {
        s.roads[0].name.offset = std::numeric_limits<std::uint64_t>::max();
        s.roads[0].name.size = 2U;
    });

    // Section 2: Roads
    check_mut("Roads empty", [](MapSnapshotV2& s) { s.roads.clear(); });
    check_mut("Roads zero length", [](MapSnapshotV2& s) { s.roads[0].length = 0.0; });
    check_mut("Roads negative length", [](MapSnapshotV2& s) { s.roads[0].length = -5.0; });
    check_mut("Roads NaN length", [](MapSnapshotV2& s) { s.roads[0].length = kNaN; });
    check_mut("Roads OOB section range", [](MapSnapshotV2& s) {
        s.roads[0].first_section = std::numeric_limits<std::uint32_t>::max();
        s.roads[0].section_count = 2U;
    });
    check_mut("Roads OOB reference point range", [](MapSnapshotV2& s) {
        s.roads[0].reference_point_count =
            static_cast<std::uint32_t>(s.reference_points.size() + 1U);
    });

    // Section 3: LaneSections (including orphan section!)
    check_mut("LaneSections OOB road_index", [](MapSnapshotV2& s) {
        s.lane_sections[0].road_index = static_cast<std::uint32_t>(s.roads.size());
    });
    check_mut("LaneSections negative s0", [](MapSnapshotV2& s) { s.lane_sections[0].s0 = -0.1; });
    check_mut("LaneSections end_s <= s0", [](MapSnapshotV2& s) {
        s.lane_sections[0].end_s = s.lane_sections[0].s0;
    });
    check_mut("LaneSections end_s > road length", [](MapSnapshotV2& s) {
        s.lane_sections[0].end_s = s.roads[s.lane_sections[0].road_index].length + 1.0;
    });
    check_mut("LaneSections NaN end_s", [](MapSnapshotV2& s) { s.lane_sections[0].end_s = kNaN; });
    check_mut("LaneSections OOB lane range", [](MapSnapshotV2& s) {
        s.lane_sections[0].lane_count = static_cast<std::uint32_t>(s.lanes.size() + 1U);
    });
    check_mut("LaneSections orphan unreferenced corrupt section", [](MapSnapshotV2& s) {
        LaneSectionRecord orphan;
        orphan.road_index = 999999U;
        orphan.s0 = kNaN;
        orphan.end_s = kInf;
        orphan.first_lane = 999999U;
        orphan.lane_count = 5U;
        s.lane_sections.push_back(orphan);
    });

    // Section 4: Lanes
    check_mut("Lanes OOB road_index", [](MapSnapshotV2& s) {
        s.lanes[0].road_index = static_cast<std::uint32_t>(s.roads.size());
    });
    check_mut("Lanes OOB section_index", [](MapSnapshotV2& s) {
        s.lanes[0].section_index = static_cast<std::uint32_t>(s.lane_sections.size());
    });
    check_mut("Lanes NaN speed_kmh", [](MapSnapshotV2& s) { s.lanes[0].speed_kmh = kNaN; });
    check_mut("Lanes negative speed_kmh", [](MapSnapshotV2& s) { s.lanes[0].speed_kmh = -1.0; });
    check_mut("Lanes invalid width_source=3", [](MapSnapshotV2& s) { s.lanes[0].width_source = 3U; });
    check_mut("Lanes center lane with width_source", [](MapSnapshotV2& s) {
        for (LaneRecord& lane : s.lanes)
            if (lane.id == 0)
                lane.width_source = 1U;
    });
    check_mut("Lanes width_source=1 with width_count=0", [](MapSnapshotV2& s) {
        for (LaneRecord& lane : s.lanes)
            if (lane.id != 0)
            {
                lane.width_source = 1U;
                lane.width_count = 0U;
                break;
            }
    });
    check_mut("Lanes OOB center_point range", [](MapSnapshotV2& s) {
        s.lanes[0].center_point_count = static_cast<std::uint32_t>(s.lane_points.size() + 1U);
    });
    check_mut("Lanes OOB border_point range", [](MapSnapshotV2& s) {
        s.lanes[0].border_point_count = static_cast<std::uint32_t>(s.border_points.size() + 1U);
    });
    check_mut("Lanes OOB logic_point range", [](MapSnapshotV2& s) {
        s.lanes[0].logic_point_count = static_cast<std::uint32_t>(s.logic_points.size() + 1U);
    });

    // Section 5: Widths
    check_mut("Widths NaN coefficient", [](MapSnapshotV2& s) { s.widths[0].c = kNaN; });
    check_mut("Widths Inf s0", [](MapSnapshotV2& s) { s.widths[0].s0 = kInf; });

    // Section 6: LanePoints
    check_mut("LanePoints NaN x", [](MapSnapshotV2& s) { s.lane_points[0].x = kNaN; });
    check_mut("LanePoints negative s", [](MapSnapshotV2& s) { s.lane_points[0].s = -0.01; });

    // Section 7: BorderPoints
    check_mut("BorderPoints Inf y", [](MapSnapshotV2& s) { s.border_points[0].y = -kInf; });

    // Section 8: RoadMarks
    check_mut("RoadMarks OOB lane_index", [](MapSnapshotV2& s) {
        s.road_marks[0].lane_index = static_cast<std::uint32_t>(s.lanes.size());
    });
    check_mut("RoadMarks s1 <= s0", [](MapSnapshotV2& s) {
        s.road_marks[0].s1 = s.road_marks[0].s0;
    });
    check_mut("RoadMarks NaN width", [](MapSnapshotV2& s) { s.road_marks[0].width = kNaN; });
    check_mut("RoadMarks OOB color StringRef", [](MapSnapshotV2& s) {
        s.road_marks[0].color.size = s.string_data.size() + 5U;
    });
    check_mut("RoadMarks OOB point range", [](MapSnapshotV2& s) {
        s.road_marks[0].point_count = static_cast<std::uint32_t>(s.road_mark_points.size() + 1U);
    });

    // Section 9: RoadMarkPoints
    check_mut("RoadMarkPoints NaN z", [](MapSnapshotV2& s) { s.road_mark_points[0].z = kNaN; });

    // Section 10: ReferencePoints
    check_mut("ReferencePoints NaN yaw", [](MapSnapshotV2& s) { s.reference_points[0].yaw = kNaN; });

    // Section 11: LogicPoints
    check_mut("LogicPoints Inf t", [](MapSnapshotV2& s) { s.logic_points[0].t = kInf; });

    // Section 12: LaneLinks
    check_mut("LaneLinks OOB from_lane", [](MapSnapshotV2& s) {
        s.lane_links[0].from_lane = static_cast<std::uint32_t>(s.lanes.size());
    });
    check_mut("LaneLinks negative weight", [](MapSnapshotV2& s) { s.lane_links[0].weight = -1.0; });
    check_mut("LaneLinks invalid from_at_begin=2", [](MapSnapshotV2& s) {
        s.lane_links[0].from_at_begin = 2U;
    });

    // Section 13: RoutingEdges
    check_mut("RoutingEdges OOB to_lane", [](MapSnapshotV2& s) {
        s.routing_edges[0].to_lane = static_cast<std::uint32_t>(s.lanes.size());
    });
    check_mut("RoutingEdges NaN weight", [](MapSnapshotV2& s) { s.routing_edges[0].weight = kNaN; });
    check_mut("RoutingEdges directed!=1", [](MapSnapshotV2& s) { s.routing_edges[0].directed = 0U; });

    // Section 14: Signals
    check_mut("Signals OOB road_index", [](MapSnapshotV2& s) {
        s.signals[0].road_index = static_cast<std::uint32_t>(s.roads.size());
    });
    check_mut("Signals NaN value", [](MapSnapshotV2& s) { s.signals[0].value = kNaN; });
    check_mut("Signals invalid is_dynamic=2", [](MapSnapshotV2& s) { s.signals[0].is_dynamic = 2U; });
    check_mut("Signals OOB lane_ref", [](MapSnapshotV2& s) {
        s.signals[0].lane_ref_count = static_cast<std::uint32_t>(s.signal_lanes.size() + 1U);
    });

    // Section 15: SignalLanes
    check_mut("SignalLanes OOB lane_index", [](MapSnapshotV2& s) {
        s.signal_lanes[0].lane_index = static_cast<std::uint32_t>(s.lanes.size());
    });

    // Section 16: Objects
    check_mut("Objects OOB road_index", [](MapSnapshotV2& s) {
        s.objects[0].road_index = static_cast<std::uint32_t>(s.roads.size());
    });
    check_mut("Objects NaN hdg", [](MapSnapshotV2& s) { s.objects[0].hdg = kNaN; });
    check_mut("Objects invalid is_dynamic=9", [](MapSnapshotV2& s) { s.objects[0].is_dynamic = 9U; });
    check_mut("Objects OOB outline range", [](MapSnapshotV2& s) {
        s.objects[0].outline_count = static_cast<std::uint32_t>(s.object_corners.size() + 1U);
    });
    check_mut("Objects OOB repeat range", [](MapSnapshotV2& s) {
        s.objects[0].repeat_count = static_cast<std::uint32_t>(s.object_repeats.size() + 1U);
    });

    // Section 17: ObjectCorners
    check_mut("ObjectCorners NaN height", [](MapSnapshotV2& s) { s.object_corners[0].height = kNaN; });

    // Section 18: ObjectRepeats
    check_mut("ObjectRepeats Inf distance", [](MapSnapshotV2& s) { s.object_repeats[0].distance = kInf; });

    // Section 19: Route
    check_mut("Route OOB road_index", [](MapSnapshotV2& s) {
        s.route[0].road_index = static_cast<std::uint32_t>(s.roads.size());
    });
    check_mut("Route invalid increasing_s=2", [](MapSnapshotV2& s) { s.route[0].increasing_s = 2U; });
    check_mut("Route has_route without route records", [](MapSnapshotV2& s) { s.route.clear(); });
    check_mut("Route records without has_route flag", [](MapSnapshotV2& s) { s.has_route = false; });
    check_mut("Route negative start_road_index", [](MapSnapshotV2& s) { s.start_road_index = -1; });
    check_mut("Route OOB goal_road_index", [](MapSnapshotV2& s) {
        s.goal_road_index = static_cast<std::int32_t>(s.roads.size());
    });
    check_mut("Route NaN goal_t", [](MapSnapshotV2& s) { s.goal_t = kNaN; });
}

// Deterministic mutation + random-buffer fuzzing.
// Property: Deserialize() never crashes or invokes UB, and whenever it accepts
// a mutated buffer, the resulting MapSnapshotV2 passes Validate() and cleanly
// round-trips idempotently through Serialize() -> Deserialize() -> Serialize().
void TestMutationFuzzing(const std::vector<std::vector<std::uint8_t>>& corpus)
{
    std::mt19937_64 rng(0x4E574D41505632ULL); // fixed seed for reproducible CI
    constexpr std::size_t kMutationsPerSeed = 600U;
    constexpr std::size_t kRandomBuffers = 200U;

    const auto verify_candidate = [](const std::uint8_t* data, const std::size_t size) {
        MapSnapshotV2 parsed;
        std::string error;
        if (MapSnapshotV2::Deserialize(data, size, &parsed, &error))
        {
            CHECK(parsed.Validate(&error));
            const std::vector<std::uint8_t> reserialized = parsed.Serialize(&error);
            CHECK(!reserialized.empty());
            MapSnapshotV2 second;
            CHECK(MapSnapshotV2::Deserialize(reserialized.data(), reserialized.size(),
                                             &second, &error));
            const std::vector<std::uint8_t> reserialized_again = second.Serialize(&error);
            CHECK(reserialized == reserialized_again);
        }
        else
        {
            CHECK(!error.empty());
            CHECK(parsed.roads.empty());
        }
    };

    const std::array<std::uint64_t, 6> interesting_words = {
        0ULL,
        1ULL,
        0xFFFFFFFFULL,
        0xFFFFFFFFFFFFFFFFULL,
        0x7FF8000000000000ULL, // quiet NaN double
        0xFFF0000000000000ULL  // -Inf double
    };

    for (const std::vector<std::uint8_t>& seed : corpus)
    {
        REQUIRE(!seed.empty());
        for (std::size_t iter = 0; iter < kMutationsPerSeed; ++iter)
        {
            std::vector<std::uint8_t> mutated = seed;
            const std::uint64_t mode = rng() % 5U;
            if (mode == 0U)
            {
                // 1..4 single-bit flips anywhere in header, section table, or payload
                const std::size_t flips = 1U + static_cast<std::size_t>(rng() % 4U);
                for (std::size_t f = 0; f < flips; ++f)
                {
                    const std::size_t pos = static_cast<std::size_t>(rng() % mutated.size());
                    const std::uint8_t bit = static_cast<std::uint8_t>(1U << (rng() % 8U));
                    mutated[pos] ^= bit;
                }
            }
            else if (mode == 1U && mutated.size() >= sizeof(std::uint64_t))
            {
                // Overwrite an 8-byte window with an adversarial integer/IEEE-754 pattern
                const std::size_t pos =
                    static_cast<std::size_t>(rng() % (mutated.size() - sizeof(std::uint64_t) + 1U));
                const std::uint64_t word = interesting_words[rng() % interesting_words.size()];
                std::memcpy(mutated.data() + pos, &word, sizeof(word));
            }
            else if (mode == 2U)
            {
                // Random truncation (also exercise updating total_size to match truncated length)
                const std::size_t new_size = static_cast<std::size_t>(rng() % mutated.size());
                mutated.resize(new_size);
                if ((rng() & 1U) != 0U && mutated.size() >= sizeof(SnapshotHeader))
                {
                    SnapshotHeader h = ReadHeader(mutated);
                    h.total_size = mutated.size();
                    WriteHeader(&mutated, h);
                }
            }
            else if (mode == 3U)
            {
                // Targeted corruption in the section table
                const std::size_t table_start = sizeof(SnapshotHeader);
                const std::size_t table_bytes = sizeof(SectionEntry) * kSectionCount;
                if (mutated.size() >= table_start + table_bytes)
                {
                    const std::size_t pos =
                        table_start + static_cast<std::size_t>(rng() % table_bytes);
                    mutated[pos] = static_cast<std::uint8_t>(rng() & 0xFFU);
                }
            }
            else
            {
                // Random byte run overwrite
                const std::size_t len = 1U + static_cast<std::size_t>(rng() % 16U);
                const std::size_t pos = static_cast<std::size_t>(rng() % mutated.size());
                for (std::size_t i = 0; i < len && pos + i < mutated.size(); ++i)
                    mutated[pos + i] = static_cast<std::uint8_t>(rng() & 0xFFU);
            }
            verify_candidate(mutated.data(), mutated.size());
        }
    }

    for (std::size_t i = 0; i < kRandomBuffers; ++i)
    {
        const std::size_t len = static_cast<std::size_t>(rng() % 2048U);
        std::vector<std::uint8_t> noise(len);
        for (std::size_t b = 0; b < len; ++b)
            noise[b] = static_cast<std::uint8_t>(rng() & 0xFFU);
        if ((i & 1U) != 0U && len >= sizeof(kSnapshotMagic))
            std::memcpy(noise.data(), kSnapshotMagic, sizeof(kSnapshotMagic));
        verify_candidate(noise.data(), noise.size());
    }
}

} // namespace

int main(int argc, char** argv)
{
    REQUIRE(argc == 2);
    const std::string root = argv[1];

    const MapSnapshotV2 full = BuildFullBaseline(root);
    TestHeaderAndSectionTableCorruption(full);
    TestEverySectionRecordCorruption(full);

    std::string error;
    std::vector<std::vector<std::uint8_t>> corpus;
    corpus.push_back(full.Serialize(&error));

    {
        MapSnapshotV2 no_route = full;
        no_route.ClearRoute();
        corpus.push_back(no_route.Serialize(&error));
    }
    {
        odr::OpenDriveMap map1111(root + "/1111.xodr");
        REQUIRE(map1111.is_valid());
        MapSnapshotV2 snap1111;
        REQUIRE(snap1111.Build(map1111, BuildOptions(), &error));
        corpus.push_back(snap1111.Serialize(&error));
    }

    TestMutationFuzzing(corpus);
    return newmap_test::finish("map_snapshot_v2_corruption_test");
}
