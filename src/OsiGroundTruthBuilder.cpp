#include "OsiGroundTruthBuilder.h"

#include "LaneTopology.h"
#include "RoadMark.h"

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace odr
{
namespace osi
{
namespace
{

constexpr std::uint64_t kInvalidOsiId = std::numeric_limits<std::uint64_t>::max();
constexpr double        kPi = 3.14159265358979323846;

std::string Number(const double value)
{
    std::ostringstream stream;
    stream << std::setprecision(17) << value;
    return stream.str();
}

std::string LaneKeyString(const char* prefix, const LaneKey& key)
{
    return std::string(prefix) + "/" + key.road_id + "/" + Number(key.lanesection_s0) + "/" + std::to_string(key.lane_id);
}

std::string EdgeKeyString(const std::string& road_id, const double lane_section_s, const int edge_lane_id)
{
    return road_id + "/" + Number(lane_section_s) + "/" + std::to_string(edge_lane_id);
}

class StaticIdRegistry
{
public:
    std::uint64_t Get(const std::string& key)
    {
        const auto existing = key_to_id_.find(key);
        if (existing != key_to_id_.end())
            return existing->second;

        // FNV-1a gives stable IDs across platforms and executions. Linear
        // probing is deterministic because OpenDriveMap containers are ordered.
        std::uint64_t hash = UINT64_C(14695981039346656037);
        for (const unsigned char ch : key)
        {
            hash ^= ch;
            hash *= UINT64_C(1099511628211);
        }
        hash = (hash & kDynamicIdNamespaceEnd) | kStaticIdNamespaceBegin;
        if (hash == kInvalidOsiId)
            hash = kStaticIdNamespaceBegin;

        while (id_to_key_.count(hash) != 0 && id_to_key_.at(hash) != key)
        {
            ++hash;
            if (hash == kInvalidOsiId)
                hash = kStaticIdNamespaceBegin;
        }
        key_to_id_.emplace(key, hash);
        id_to_key_.emplace(hash, key);
        return hash;
    }

    std::vector<std::pair<std::string, std::uint64_t>> Entries() const
    {
        return {key_to_id_.begin(), key_to_id_.end()};
    }

private:
    std::map<std::string, std::uint64_t> key_to_id_;
    std::map<std::uint64_t, std::string> id_to_key_;
};

void SetVersion(osi3::InterfaceVersion* version)
{
    version->set_version_major(3);
    version->set_version_minor(7);
    version->set_version_patch(0);
}

void SetTimestamp(const Timestamp& input, osi3::Timestamp* output)
{
    if (input.seconds < 0)
        throw std::invalid_argument("OSI timestamp seconds must be non-negative");
    if (input.nanos > 999999999U)
        throw std::invalid_argument("OSI timestamp nanos must be in [0, 999999999]");
    output->set_seconds(input.seconds);
    output->set_nanos(input.nanos);
}

bool IsFinite(const Vector3& value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool IsFinite(const Orientation3& value)
{
    return std::isfinite(value.roll) && std::isfinite(value.pitch) && std::isfinite(value.yaw);
}

void RequireFinite(const Vector3& value, const char* name)
{
    if (!IsFinite(value))
        throw std::invalid_argument(std::string(name) + " must contain finite values");
}

void RequireFinite(const Orientation3& value, const char* name)
{
    if (!IsFinite(value))
        throw std::invalid_argument(std::string(name) + " must contain finite values");
}

void SetVector(const Vector3& input, osi3::Vector3d* output)
{
    output->set_x(input.x);
    output->set_y(input.y);
    output->set_z(input.z);
}

void SetVector(const Vec3D& input, osi3::Vector3d* output)
{
    output->set_x(input[0]);
    output->set_y(input[1]);
    output->set_z(input[2]);
}

void SetOrientation(const Orientation3& input, osi3::Orientation3d* output)
{
    output->set_roll(input.roll);
    output->set_pitch(input.pitch);
    output->set_yaw(input.yaw);
}

void AddOpenDriveLaneReference(const LaneKey& key, osi3::ExternalReference* reference)
{
    reference->set_type("net.asam.opendrive");
    reference->add_identifier(key.road_id);
    reference->add_identifier(Number(key.lanesection_s0));
    reference->add_identifier(std::to_string(key.lane_id));
}

void AddOpenDriveSignalReference(const RoadSignal& signal, osi3::ExternalReference* reference)
{
    reference->set_type("net.asam.opendrive");
    reference->add_identifier(signal.road_id);
    reference->add_identifier(signal.id);
}

osi3::Lane::Classification::Subtype PhysicalLaneSubtype(const std::string& type)
{
    using Classification = osi3::Lane::Classification;
    if (type == "driving" || type == "bidirectional")
        return Classification::SUBTYPE_NORMAL;
    if (type == "biking")
        return Classification::SUBTYPE_BIKING;
    if (type == "sidewalk")
        return Classification::SUBTYPE_SIDEWALK;
    if (type == "parking")
        return Classification::SUBTYPE_PARKING;
    if (type == "stop")
        return Classification::SUBTYPE_STOP;
    if (type == "restricted")
        return Classification::SUBTYPE_RESTRICTED;
    if (type == "border")
        return Classification::SUBTYPE_BORDER;
    if (type == "shoulder")
        return Classification::SUBTYPE_SHOULDER;
    if (type == "exit")
        return Classification::SUBTYPE_EXIT;
    if (type == "entry")
        return Classification::SUBTYPE_ENTRY;
    if (type == "onRamp")
        return Classification::SUBTYPE_ONRAMP;
    if (type == "offRamp")
        return Classification::SUBTYPE_OFFRAMP;
    if (type == "connectingRamp")
        return Classification::SUBTYPE_CONNECTINGRAMP;
    return Classification::SUBTYPE_OTHER;
}

bool IsPhysicallyDrivingLane(const std::string& type)
{
    return type == "driving" || type == "bidirectional" || type == "entry" || type == "exit" || type == "onRamp" ||
           type == "offRamp" || type == "connectingRamp";
}

bool HasPhysicalLaneCorrespondence(const std::string& type)
{
    // OSI 3.7 explicitly states that these LogicalLane types have no value in
    // physical_lane_reference because Lane::Classification::Subtype has no
    // corresponding subtype for them.
    return type != "median" && type != "curb" && type != "tram" && type != "rail";
}

osi3::LogicalLane::Type LogicalLaneType(const std::string& type)
{
    using Logical = osi3::LogicalLane;
    if (type == "driving" || type == "bidirectional")
        return Logical::TYPE_NORMAL;
    if (type == "biking")
        return Logical::TYPE_BIKING;
    if (type == "sidewalk")
        return Logical::TYPE_SIDEWALK;
    if (type == "parking")
        return Logical::TYPE_PARKING;
    if (type == "stop")
        return Logical::TYPE_STOP;
    if (type == "restricted")
        return Logical::TYPE_RESTRICTED;
    if (type == "border")
        return Logical::TYPE_BORDER;
    if (type == "shoulder")
        return Logical::TYPE_SHOULDER;
    if (type == "exit")
        return Logical::TYPE_EXIT;
    if (type == "entry")
        return Logical::TYPE_ENTRY;
    if (type == "onRamp")
        return Logical::TYPE_ONRAMP;
    if (type == "offRamp")
        return Logical::TYPE_OFFRAMP;
    if (type == "connectingRamp")
        return Logical::TYPE_CONNECTINGRAMP;
    if (type == "median")
        return Logical::TYPE_MEDIAN;
    if (type == "curb")
        return Logical::TYPE_CURB;
    if (type == "rail")
        return Logical::TYPE_RAIL;
    if (type == "tram")
        return Logical::TYPE_TRAM;
    return Logical::TYPE_OTHER;
}

osi3::LaneBoundary::Classification::Type BoundaryType(const std::string& type)
{
    using Classification = osi3::LaneBoundary::Classification;
    if (type == "none")
        return Classification::TYPE_NO_LINE;
    if (type == "solid" || type == "solid solid")
        return Classification::TYPE_SOLID_LINE;
    if (type == "broken" || type == "broken broken")
        return Classification::TYPE_DASHED_LINE;
    if (type == "botts dots")
        return Classification::TYPE_BOTTS_DOTS;
    if (type == "curb")
        return Classification::TYPE_CURB;
    if (type == "grass")
        return Classification::TYPE_GRASS_EDGE;
    if (type == "road edge" || type == "edge")
        return Classification::TYPE_ROAD_EDGE;
    return Classification::TYPE_OTHER;
}

osi3::LaneBoundary::Classification::Color BoundaryColor(const std::string& color, const bool no_line)
{
    using Classification = osi3::LaneBoundary::Classification;
    if (no_line)
        return Classification::COLOR_NONE;
    if (color == "standard" || color == "white")
        return Classification::COLOR_WHITE;
    if (color == "yellow")
        return Classification::COLOR_YELLOW;
    if (color == "red")
        return Classification::COLOR_RED;
    if (color == "blue")
        return Classification::COLOR_BLUE;
    if (color == "green")
        return Classification::COLOR_GREEN;
    if (color == "orange")
        return Classification::COLOR_ORANGE;
    return Classification::COLOR_OTHER;
}

osi3::LogicalLaneBoundary::PassingRule PassingRule(const RoadMarkGroup* group)
{
    using Boundary = osi3::LogicalLaneBoundary;
    if (group == nullptr)
        return Boundary::PASSING_RULE_OTHER;
    if (group->lane_change == "none")
        return Boundary::PASSING_RULE_NONE_ALLOWED;
    if (group->lane_change == "increase")
        return Boundary::PASSING_RULE_INCREASING_T;
    if (group->lane_change == "decrease")
        return Boundary::PASSING_RULE_DECREASING_T;
    if (group->lane_change == "both")
        return Boundary::PASSING_RULE_BOTH_ALLOWED;
    return Boundary::PASSING_RULE_OTHER;
}

struct BoundaryPiece
{
    double                     start_s = 0.0;
    double                     end_s = 0.0;
    std::uint64_t              logical_id = 0;
    std::vector<std::uint64_t> physical_ids;
};

struct MarkingLine
{
    std::string type;
    double      width = 0.0;
    double      height = 0.0;
    double      t_offset = 0.0;
    double      dash_length = 0.0;
    double      dash_space = 0.0;
    double      dash_s_offset = 0.0;
};

std::vector<MarkingLine> MarkingLines(const RoadMarkGroup* group)
{
    if (group == nullptr)
        return {{"none", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    const double fallback_width = group->width > 0.0 ? group->width
                                                      : (group->weight == "bold" ? ROADMARK_WEIGHT_BOLD_WIDTH : ROADMARK_WEIGHT_STANDARD_WIDTH);
    if (group->roadmark_lines.empty())
    {
        const std::size_t separator = group->type.find(' ');
        if (separator != std::string::npos)
        {
            const std::string first = group->type.substr(0, separator);
            const std::string second = group->type.substr(separator + 1);
            const bool supported_pair =
                (first == "solid" || first == "broken") &&
                (second == "solid" || second == "broken");
            if (supported_pair)
            {
                const double line_width =
                    group->weight == "bold" ? ROADMARK_WEIGHT_BOLD_WIDTH
                                              : ROADMARK_WEIGHT_STANDARD_WIDTH;
                const double total_width =
                    group->width > 2.0 * line_width ? group->width
                                                     : 2.0 * line_width;
                const double offset = 0.5 * (total_width - line_width);
                return {{first, line_width, group->height, -offset, 0.0, 0.0, 0.0},
                        {second, line_width, group->height, offset, 0.0, 0.0, 0.0}};
            }
        }
        return {{group->type, fallback_width, group->height, 0.0, 0.0, 0.0, 0.0}};
    }

    std::vector<MarkingLine> result;
    for (const RoadMarksLine& line : group->roadmark_lines)
    {
        const std::string type = line.name.empty() ? group->type : line.name;
        result.push_back({type,
                          line.width > 0.0 ? line.width : fallback_width,
                          group->height,
                          line.t_offset,
                          line.length,
                          line.space,
                          line.s_offset});
    }
    std::sort(result.begin(), result.end(), [](const MarkingLine& lhs, const MarkingLine& rhs) { return lhs.t_offset < rhs.t_offset; });
    return result;
}

std::set<double> BoundarySamples(const Road& road,
                                 const Lane& edge_lane,
                                 const double start_s,
                                 const double end_s,
                                 const double tolerance,
                                 const MarkingLine* marking)
{
    std::set<double> samples = road.approximate_lane_border_linear(edge_lane, start_s, end_s, tolerance, true);
    samples.insert(start_s);
    samples.insert(end_s);

    if (marking != nullptr && marking->dash_length > 0.0 && marking->dash_space > 0.0)
    {
        const double period = marking->dash_length + marking->dash_space;
        if (!std::isfinite(period) || period <= 0.0 ||
            !std::isfinite(marking->dash_s_offset))
            throw std::invalid_argument("road-mark dash geometry is not finite");
        const double initial = start_s + marking->dash_s_offset;
        const double cycles = std::floor((start_s - initial) / period);
        double dash_start = initial + cycles * period;
        if (dash_start > start_s)
            dash_start -= period;
        if (dash_start + marking->dash_length < start_s)
            dash_start += period;
        const double sample_count =
            dash_start > end_s ? 0.0 :
                                 std::floor((end_s - dash_start) / period) + 1.0;
        constexpr double kMaximumDashCount = 1000000.0;
        if (!std::isfinite(sample_count) || sample_count > kMaximumDashCount)
            throw std::length_error("road-mark dash sampling exceeds the sample limit");
        for (std::size_t index = 0;
             index < static_cast<std::size_t>(sample_count);
             ++index)
        {
            const double current_dash_start =
                dash_start + static_cast<double>(index) * period;
            if (current_dash_start >= start_s)
                samples.insert(current_dash_start);
            const double dash_end = current_dash_start + marking->dash_length;
            if (dash_end >= start_s && dash_end <= end_s)
                samples.insert(dash_end);
        }
    }
    return samples;
}

osi3::LaneBoundary::BoundaryPoint::Dash DashAt(const MarkingLine& marking, const double segment_start, const double s)
{
    using Point = osi3::LaneBoundary::BoundaryPoint;
    const double period = marking.dash_length + marking.dash_space;
    if (marking.dash_length <= 0.0 || marking.dash_space <= 0.0 || period <= 0.0)
        return Point::DASH_OTHER;
    double local = std::fmod(s - segment_start - marking.dash_s_offset, period);
    if (local < 0.0)
        local += period;
    const double epsilon = 1e-8;
    if (local < epsilon || period - local < epsilon)
        return Point::DASH_START;
    if (std::abs(local - marking.dash_length) < epsilon)
        return Point::DASH_END;
    return local < marking.dash_length ? Point::DASH_CONTINUE : Point::DASH_GAP;
}

double LaneMidT(const LaneSection& section, const Lane& lane, const double s)
{
    const Lane& inner = section.id_to_lane.at(next_towards_zero(lane.id));
    return 0.5 * (inner.outer_border.get(s) + lane.outer_border.get(s));
}

int AdjacentLaneId(const LaneSection& section, const int lane_id, const bool left)
{
    auto iter = section.id_to_lane.find(lane_id);
    if (iter == section.id_to_lane.end())
        return 0;
    if (left)
    {
        ++iter;
        if (iter != section.id_to_lane.end() && iter->first == 0)
            ++iter;
        return iter == section.id_to_lane.end() ? 0 : iter->first;
    }
    if (iter == section.id_to_lane.begin())
        return 0;
    --iter;
    if (iter->first == 0)
    {
        if (iter == section.id_to_lane.begin())
            return 0;
        --iter;
    }
    return iter->first;
}

Mat3D Multiply(const Mat3D& lhs, const Mat3D& rhs)
{
    Mat3D result{};
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t column = 0; column < 3; ++column)
            for (std::size_t index = 0; index < 3; ++index)
                result[row][column] += lhs[row][index] * rhs[index][column];
    return result;
}

Orientation3 MatrixToEuler(const Mat3D& matrix)
{
    Orientation3 result;
    result.pitch = std::asin(std::max(-1.0, std::min(1.0, -matrix[2][0])));
    const double cos_pitch = std::cos(result.pitch);
    if (std::abs(cos_pitch) > 1e-10)
    {
        result.roll = std::atan2(matrix[2][1], matrix[2][2]);
        result.yaw = std::atan2(matrix[1][0], matrix[0][0]);
    }
    else
    {
        result.roll = 0.0;
        result.yaw = std::atan2(-matrix[0][1], matrix[1][1]);
    }
    return result;
}

bool IsDynamicSignal(const RoadSignal& signal)
{
    const std::string raw = signal.xml_node.attribute("dynamic").as_string("");
    return signal.is_dynamic || raw == "yes" || raw == "true" || raw == "1";
}

bool SignalAppliesToLane(const Road& road,
                         const RoadSignal& signal,
                         const Lane& lane)
{
    if (lane.id == 0)
        return false;

    bool in_validity = signal.lane_validities.empty();
    for (const LaneValidityRecord& validity : signal.lane_validities)
    {
        if (lane.id >= validity.from_lane && lane.id <= validity.to_lane)
        {
            in_validity = true;
            break;
        }
    }
    if (!in_validity)
        return false;

    if (signal.orientation == "none" || signal.orientation.empty() ||
        lane.type == "bidirectional")
        return true;
    const bool travels_in_positive_s =
        road.left_hand_traffic ? lane.id > 0 : lane.id < 0;
    return signal.orientation == "+" ? travels_in_positive_s
                                      : !travels_in_positive_s;
}

osi3::TrafficSignValue::Unit SignUnit(const std::string& unit)
{
    using Value = osi3::TrafficSignValue;
    if (unit == "m")
        return Value::UNIT_METER;
    if (unit == "km")
        return Value::UNIT_KILOMETER;
    if (unit == "m/s")
        return Value::UNIT_OTHER;
    if (unit == "km/h")
        return Value::UNIT_KILOMETER_PER_HOUR;
    if (unit == "mph")
        return Value::UNIT_MILE_PER_HOUR;
    if (unit == "kg")
        return Value::UNIT_OTHER;
    if (unit == "t")
        return Value::UNIT_METRIC_TON;
    if (unit == "%")
        return Value::UNIT_PERCENTAGE;
    return Value::UNIT_OTHER;
}

template<typename Message>
std::uint64_t RequireRuntimeId(const Message& message, const char* kind)
{
    if (!message.has_id() || !message.id().has_value())
        throw std::invalid_argument(std::string(kind) + " must have an ID");
    const std::uint64_t id = message.id().value();
    if (id > kDynamicIdNamespaceEnd)
        throw std::invalid_argument(std::string(kind) + " ID must be in the runtime (lower-half) namespace");
    return id;
}

void RegisterId(const std::uint64_t id, const char* kind, std::map<std::uint64_t, std::string>* ids)
{
    const auto inserted = ids->emplace(id, kind);
    if (!inserted.second)
        throw std::invalid_argument(std::string("duplicate global OSI ID ") + std::to_string(id) + " in " + kind + " and " + inserted.first->second);
}

void RequirePositiveDimension(const osi3::Dimension3d& dimension, const char* kind)
{
    if (!dimension.has_length() || !dimension.has_width() || !dimension.has_height() || !std::isfinite(dimension.length()) ||
        !std::isfinite(dimension.width()) || !std::isfinite(dimension.height()) || dimension.length() <= 0.0 || dimension.width() <= 0.0 ||
        dimension.height() <= 0.0)
        throw std::invalid_argument(std::string(kind) + " must have finite positive length, width and height");
}

void RequireFiniteNumbers(const google::protobuf::Message& message, const char* kind)
{
    const google::protobuf::Descriptor* descriptor = message.GetDescriptor();
    const google::protobuf::Reflection* reflection = message.GetReflection();
    for (int field_index = 0; field_index < descriptor->field_count(); ++field_index)
    {
        const google::protobuf::FieldDescriptor* field = descriptor->field(field_index);
        const int count = field->is_repeated() ? reflection->FieldSize(message, field) : (reflection->HasField(message, field) ? 1 : 0);
        for (int value_index = 0; value_index < count; ++value_index)
        {
            if (field->cpp_type() == google::protobuf::FieldDescriptor::CPPTYPE_DOUBLE)
            {
                const double value = field->is_repeated() ? reflection->GetRepeatedDouble(message, field, value_index)
                                                          : reflection->GetDouble(message, field);
                if (!std::isfinite(value))
                    throw std::invalid_argument(std::string(kind) + " contains non-finite " + field->full_name());
            }
            else if (field->cpp_type() == google::protobuf::FieldDescriptor::CPPTYPE_FLOAT)
            {
                const float value = field->is_repeated() ? reflection->GetRepeatedFloat(message, field, value_index)
                                                         : reflection->GetFloat(message, field);
                if (!std::isfinite(value))
                    throw std::invalid_argument(std::string(kind) + " contains non-finite " + field->full_name());
            }
            else if (field->cpp_type() == google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE)
            {
                const google::protobuf::Message& child = field->is_repeated()
                                                               ? reflection->GetRepeatedMessage(message, field, value_index)
                                                               : reflection->GetMessage(message, field);
                RequireFiniteNumbers(child, kind);
            }
        }
    }
}

template<typename Message>
void CopyMessages(const std::vector<Message>& input, google::protobuf::RepeatedPtrField<Message>* output)
{
    for (const Message& value : input)
        *output->Add() = value;
}

void RequireKnownLaneId(const osi3::Identifier& id,
                        const std::set<std::uint64_t>& known_ids,
                        const char* kind)
{
    if (!id.has_value() || known_ids.count(id.value()) == 0)
        throw std::invalid_argument(std::string(kind) + " contains a lane reference that is not present in this static map");
}

template<typename Classification>
void RequireKnownLaneAssignments(const Classification& classification,
                                 const std::set<std::uint64_t>& physical_lane_ids,
                                 const std::set<std::uint64_t>& logical_lane_ids,
                                 const char* kind)
{
    for (const osi3::Identifier& id : classification.assigned_lane_id())
        RequireKnownLaneId(id, physical_lane_ids, kind);
    for (const osi3::LogicalLaneAssignment& assignment : classification.logical_lane_assignment())
    {
        if (!assignment.has_assigned_lane_id())
            throw std::invalid_argument(std::string(kind) + " contains a LogicalLaneAssignment without assigned_lane_id");
        RequireKnownLaneId(assignment.assigned_lane_id(), logical_lane_ids, kind);
    }
}

struct ValidatedRouteLaneSegment
{
    const osi3::LogicalLane* lane = nullptr;
    double                   start_s = 0.0;
    double                   end_s = 0.0;
};

constexpr double kRouteConnectivityTolerance = 1e-6;

bool RangesOverlap(const double first_begin,
                   const double first_end,
                   const double second_begin,
                   const double second_end)
{
    const double first_min = std::min(first_begin, first_end);
    const double first_max = std::max(first_begin, first_end);
    const double second_min = std::min(second_begin, second_end);
    const double second_max = std::max(second_begin, second_end);
    return std::min(first_max, second_max) + kRouteConnectivityTolerance >=
           std::max(first_min, second_min);
}

bool RelationOverlapsSegments(const osi3::LogicalLane::LaneRelation& relation,
                              const ValidatedRouteLaneSegment& source,
                              const ValidatedRouteLaneSegment& other)
{
    if (!relation.has_other_lane_id() || !relation.other_lane_id().has_value() ||
        relation.other_lane_id().value() != other.lane->id().value())
        return false;

    const double source_begin = relation.has_start_s() ? relation.start_s() : source.lane->start_s();
    const double source_end = relation.has_end_s() ? relation.end_s() : source.lane->end_s();
    const double other_begin = relation.has_start_s_other() ? relation.start_s_other() : other.lane->start_s();
    const double other_end = relation.has_end_s_other() ? relation.end_s_other() : other.lane->end_s();
    const double relation_span = source_end - source_begin;
    if (std::abs(relation_span) <= kRouteConnectivityTolerance)
        return false;

    const double overlap_begin =
        std::max(std::min(source.start_s, source.end_s),
                 std::min(source_begin, source_end));
    const double overlap_end =
        std::min(std::max(source.start_s, source.end_s),
                 std::max(source_begin, source_end));
    if (overlap_end + kRouteConnectivityTolerance < overlap_begin)
        return false;

    // LaneRelation describes corresponding longitudinal intervals, not just
    // two independent bounding ranges. Project the source overlap through the
    // relation so disjoint pieces at opposite ends of adjacent lanes are not
    // mistaken for one continuous RouteSegment. This also handles reversed
    // start_s_other/end_s_other mappings.
    const double first_ratio = (overlap_begin - source_begin) / relation_span;
    const double second_ratio = (overlap_end - source_begin) / relation_span;
    const double mapped_begin =
        other_begin + first_ratio * (other_end - other_begin);
    const double mapped_end =
        other_begin + second_ratio * (other_end - other_begin);
    return RangesOverlap(other.start_s, other.end_s,
                         mapped_begin, mapped_end);
}

bool RouteLaneSegmentsAreAdjacent(const ValidatedRouteLaneSegment& first,
                                  const ValidatedRouteLaneSegment& second)
{
    for (const osi3::LogicalLane::LaneRelation& relation : first.lane->left_adjacent_lane())
        if (RelationOverlapsSegments(relation, first, second))
            return true;
    for (const osi3::LogicalLane::LaneRelation& relation : first.lane->right_adjacent_lane())
        if (RelationOverlapsSegments(relation, first, second))
            return true;
    for (const osi3::LogicalLane::LaneRelation& relation : first.lane->overlapping_lane())
        if (RelationOverlapsSegments(relation, first, second))
            return true;
    for (const osi3::LogicalLane::LaneRelation& relation : second.lane->left_adjacent_lane())
        if (RelationOverlapsSegments(relation, second, first))
            return true;
    for (const osi3::LogicalLane::LaneRelation& relation : second.lane->right_adjacent_lane())
        if (RelationOverlapsSegments(relation, second, first))
            return true;
    for (const osi3::LogicalLane::LaneRelation& relation : second.lane->overlapping_lane())
        if (RelationOverlapsSegments(relation, second, first))
            return true;
    return false;
}

bool RouteLaneSegmentsConnect(const ValidatedRouteLaneSegment& first,
                              const ValidatedRouteLaneSegment& second)
{
    if (first.lane->id().value() == second.lane->id().value())
        return std::abs(first.end_s - second.start_s) <= kRouteConnectivityTolerance;

    const bool first_at_begin =
        std::abs(first.end_s - first.lane->start_s()) <= kRouteConnectivityTolerance;
    const bool first_at_end =
        std::abs(first.end_s - first.lane->end_s()) <= kRouteConnectivityTolerance;
    const bool second_at_begin =
        std::abs(second.start_s - second.lane->start_s()) <= kRouteConnectivityTolerance;
    const bool second_at_end =
        std::abs(second.start_s - second.lane->end_s()) <= kRouteConnectivityTolerance;
    if ((!first_at_begin && !first_at_end) || (!second_at_begin && !second_at_end))
        return false;

    const auto& connections = first_at_begin ? first.lane->predecessor_lane()
                                             : first.lane->successor_lane();
    for (const osi3::LogicalLane::LaneConnection& connection : connections)
    {
        if (connection.has_other_lane_id() && connection.other_lane_id().has_value() &&
            connection.other_lane_id().value() == second.lane->id().value() &&
            connection.has_at_begin_of_other_lane() &&
            connection.at_begin_of_other_lane() == second_at_begin)
            return true;
    }
    return false;
}

void RequireConnectedRouteSegment(const std::vector<ValidatedRouteLaneSegment>& lanes)
{
    if (lanes.size() < 2)
        return;

    std::vector<bool> reached(lanes.size(), false);
    reached[0] = true;
    std::size_t reached_count = 1;
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (std::size_t first = 0; first < lanes.size(); ++first)
        {
            if (!reached[first])
                continue;
            for (std::size_t second = 0; second < lanes.size(); ++second)
            {
                if (reached[second] || !RouteLaneSegmentsAreAdjacent(lanes[first], lanes[second]))
                    continue;
                reached[second] = true;
                ++reached_count;
                changed = true;
            }
        }
    }
    if (reached_count != lanes.size())
        throw std::invalid_argument("planned route contains a route_segment whose lane segments do not form a continuous area");
}

void RequireConnectedRouteSegments(const std::vector<ValidatedRouteLaneSegment>& previous,
                                   const std::vector<ValidatedRouteLaneSegment>& next)
{
    for (const ValidatedRouteLaneSegment& first : previous)
        for (const ValidatedRouteLaneSegment& second : next)
            if (RouteLaneSegmentsConnect(first, second))
                return;
    throw std::invalid_argument("planned route contains consecutive route_segments that are not connected");
}

} // namespace

OsiGroundTruthBuilder::OsiGroundTruthBuilder(const OpenDriveMap& map, GroundTruthBuildOptions options)
{
    if (!map.is_valid())
        throw std::invalid_argument("cannot build OSI GroundTruth from an invalid OpenDRIVE map");
    if (!std::isfinite(options.geometry_tolerance) || options.geometry_tolerance <= 0.0 || options.geometry_tolerance > 0.05)
        throw std::invalid_argument("OSI geometry_tolerance must be finite and in (0, 0.05]");
    if (!std::isfinite(options.traffic_sign_depth) || options.traffic_sign_depth <= 0.0)
        throw std::invalid_argument("OSI traffic_sign_depth must be finite and positive");

    for (const auto& id_road : map.id_to_road)
    {
        const Road& road = id_road.second;
        if (!std::isfinite(road.length) || road.length <= 0.0 ||
            road.ref_line.s0_to_geometry.empty())
            throw std::invalid_argument("OpenDRIVE road " + road.id +
                                        " has no finite positive reference-line extent");
        if (road.s_to_lanesection.empty())
            throw std::invalid_argument("OpenDRIVE road " + road.id +
                                        " has no laneSection");
        for (const auto& s_section : road.s_to_lanesection)
        {
            const LaneSection& section = s_section.second;
            const double section_end = road.get_lanesection_end(section);
            if (!std::isfinite(section.s0) || !std::isfinite(section_end) ||
                !(section_end > section.s0))
                throw std::invalid_argument("OpenDRIVE road " + road.id +
                                            " contains a zero-length or invalid laneSection");
            if (section.id_to_lane.count(0) == 0)
                throw std::invalid_argument("OpenDRIVE road " + road.id +
                                            " contains a laneSection without lane 0");
        }
        for (const auto& id_signal : road.id_to_signal)
        {
            const RoadSignal& signal = id_signal.second;
            if (!std::isfinite(signal.s0) || signal.s0 < 0.0 ||
                signal.s0 > road.length)
                throw std::invalid_argument("OpenDRIVE road " + road.id +
                                            " has a signal outside its s extent");
            if (!std::isfinite(signal.t0) || !std::isfinite(signal.zOffset) ||
                !std::isfinite(signal.value) || !std::isfinite(signal.height) ||
                !std::isfinite(signal.width) || !std::isfinite(signal.hOffset) ||
                !std::isfinite(signal.pitch) || !std::isfinite(signal.roll) ||
                signal.height < 0.0 || signal.width < 0.0)
                throw std::invalid_argument("OpenDRIVE road " + road.id +
                                            " has a signal with invalid geometry/value data");
            if (signal.orientation != "+" && signal.orientation != "-" &&
                signal.orientation != "none" && !signal.orientation.empty())
                throw std::invalid_argument("OpenDRIVE road " + road.id +
                                            " has a signal with invalid orientation '" +
                                            signal.orientation + "'");
            for (const LaneValidityRecord& validity : signal.lane_validities)
            {
                if (validity.from_lane > validity.to_lane)
                    throw std::invalid_argument("OpenDRIVE road " + road.id +
                                                " has a reversed signal lane validity");
            }
        }
    }

    StaticIdRegistry registry;
    const std::string map_reference = options.map_reference.empty() ? map.xodr_file : options.map_reference;
    if (!map_reference.empty())
        static_ground_truth_.set_map_reference(map_reference);
    if (!map.proj4.empty())
        static_ground_truth_.set_proj_string(map.proj4);
    if (map.x_offs != 0.0 || map.y_offs != 0.0)
    {
        if (!std::isfinite(map.x_offs) || !std::isfinite(map.y_offs))
            throw std::invalid_argument("OpenDRIVE centering offset must be finite");
        osi3::GroundTruth::ProjFrameOffset* offset = static_ground_truth_.mutable_proj_frame_offset();
        offset->mutable_position()->set_x(map.x_offs);
        offset->mutable_position()->set_y(map.y_offs);
        offset->mutable_position()->set_z(0.0);
        offset->set_yaw(0.0);
    }

    // OSI lane topology is relative to each ReferenceLine's start/end. It must
    // not use the navigation RoutingGraph, whose edges are relative to actual
    // RHT/LHT driving direction.
    const LaneTopology topology = BuildLaneTopology(map.id_to_road,
                                                    map.id_to_junction);
    const LaneConnections& begin_connections = topology.begin_connections;
    const LaneConnections& end_connections = topology.end_connections;
    std::map<std::string, std::vector<BoundaryPiece>> edge_to_boundaries;

    // ReferenceLine is one OpenDRIVE road reference line, in increasing s.
    for (const auto& id_road : map.id_to_road)
    {
        const Road& road = id_road.second;
        if (!(road.length > 0.0) || road.ref_line.s0_to_geometry.empty())
            continue;
        osi3::ReferenceLine* output = static_ground_truth_.add_reference_line();
        output->mutable_id()->set_value(registry.Get("reference-line/" + road.id));
        output->set_type(osi3::ReferenceLine::TYPE_POLYLINE_WITH_T_AXIS);
        const std::set<double> samples = road.ref_line.approximate_linear(options.geometry_tolerance, 0.0, road.length);
        for (const double s : samples)
        {
            const Vec3D point = road.ref_line.get_xyz(s);
            const Vec3D gradient = road.ref_line.get_grad(s);
            osi3::ReferenceLine::ReferenceLinePoint* target = output->add_poly_line();
            SetVector(point, target->mutable_world_position());
            target->set_s_position(s);
            target->set_t_axis_yaw(std::atan2(gradient[1], gradient[0]) + 0.5 * kPi);
        }
    }

    // Build a continuous LogicalLaneBoundary for every OpenDRIVE border piece,
    // plus the corresponding physical LaneBoundary marking(s).
    for (const auto& id_road : map.id_to_road)
    {
        const Road& road = id_road.second;
        for (const auto& s_section : road.s_to_lanesection)
        {
            const LaneSection& section = s_section.second;
            const double section_end = road.get_lanesection_end(section);
            if (!(section_end > section.s0))
                continue;

            for (const auto& id_edge_lane : section.id_to_lane)
            {
                const Lane& edge_lane = id_edge_lane.second;
                struct Segment
                {
                    double start;
                    double end;
                    const RoadMarkGroup* group;
                    double group_start_s;
                };
                struct MarkingDeclaration
                {
                    double start_s;
                    const RoadMarkGroup* group;
                };
                std::vector<MarkingDeclaration> declarations;
                // roadMark@sOffset is relative to the laneSection in which it
                // is declared, but its marking continues into later sections
                // until another declaration on the same edge replaces it.
                for (const auto& declaration_section : road.s_to_lanesection)
                {
                    const auto declaration_lane =
                        declaration_section.second.id_to_lane.find(edge_lane.id);
                    if (declaration_lane == declaration_section.second.id_to_lane.end())
                        continue;
                    for (const RoadMarkGroup& group :
                         declaration_lane->second.roadmark_groups)
                        declarations.push_back(
                            {declaration_section.first + group.s_offset, &group});
                }
                std::stable_sort(declarations.begin(), declarations.end(),
                                 [](const MarkingDeclaration& lhs,
                                    const MarkingDeclaration& rhs) {
                                     return lhs.start_s < rhs.start_s;
                                 });
                std::vector<Segment> segments;
                double cursor = section.s0;
                const RoadMarkGroup* active_group = nullptr;
                double active_group_start = section.s0;
                std::size_t declaration_index = 0;
                while (declaration_index < declarations.size() &&
                       declarations[declaration_index].start_s <= section.s0)
                {
                    active_group = declarations[declaration_index].group;
                    active_group_start = declarations[declaration_index].start_s;
                    ++declaration_index;
                }
                for (; declaration_index < declarations.size() &&
                       declarations[declaration_index].start_s < section_end;
                     ++declaration_index)
                {
                    const MarkingDeclaration& declaration =
                        declarations[declaration_index];
                    if (declaration.start_s > cursor)
                        segments.push_back({cursor, declaration.start_s,
                                            active_group, active_group_start});
                    active_group = declaration.group;
                    active_group_start = declaration.start_s;
                    cursor = declaration.start_s;
                }
                if (cursor < section_end)
                    segments.push_back({cursor, section_end, active_group,
                                        active_group_start});

                const std::string edge_key = EdgeKeyString(road.id, section.s0, edge_lane.id);
                for (std::size_t segment_index = 0; segment_index < segments.size(); ++segment_index)
                {
                    const Segment& segment = segments[segment_index];
                    if (!(segment.end > segment.start))
                        continue;
                    BoundaryPiece piece;
                    piece.start_s = segment.start;
                    piece.end_s = segment.end;
                    piece.logical_id = registry.Get("logical-boundary/" + edge_key + "/" + std::to_string(segment_index));

                    const std::vector<MarkingLine> lines = MarkingLines(segment.group);
                    for (std::size_t line_index = 0; line_index < lines.size(); ++line_index)
                    {
                        MarkingLine line = lines[line_index];
                        // Dash phase is anchored at the original roadMark and
                        // detailed line sOffset, not reset at every segment.
                        line.dash_s_offset += segment.group_start_s - segment.start;
                        const std::uint64_t physical_id =
                            registry.Get("physical-boundary/" + edge_key + "/" + std::to_string(segment_index) + "/" + std::to_string(line_index));
                        piece.physical_ids.push_back(physical_id);

                        osi3::LaneBoundary* boundary = static_ground_truth_.add_lane_boundary();
                        boundary->mutable_id()->set_value(physical_id);
                        const auto type = BoundaryType(line.type);
                        boundary->mutable_classification()->set_type(type);
                        boundary->mutable_classification()->set_color(
                            BoundaryColor(segment.group == nullptr ? "none" : segment.group->color,
                                          type == osi3::LaneBoundary::Classification::TYPE_NO_LINE));

                        const std::set<double> samples =
                            BoundarySamples(road, edge_lane, segment.start, segment.end, options.geometry_tolerance, &line);
                        for (const double s : samples)
                        {
                            const double t = edge_lane.outer_border.get(s) + line.t_offset;
                            osi3::LaneBoundary::BoundaryPoint* point = boundary->add_boundary_line();
                            SetVector(road.get_surface_pt(s, t), point->mutable_position());
                            point->set_width(line.width);
                            point->set_height(line.height);
                            if (type == osi3::LaneBoundary::Classification::TYPE_DASHED_LINE)
                                point->set_dash(DashAt(line, segment.start, s));
                        }
                    }

                    osi3::LogicalLaneBoundary* logical = static_ground_truth_.add_logical_lane_boundary();
                    logical->mutable_id()->set_value(piece.logical_id);
                    logical->mutable_reference_line_id()->set_value(registry.Get("reference-line/" + road.id));
                    logical->set_passing_rule(PassingRule(segment.group));
                    for (const std::uint64_t physical_id : piece.physical_ids)
                        logical->add_physical_boundary_id()->set_value(physical_id);
                    const std::set<double> logical_samples =
                        BoundarySamples(road, edge_lane, segment.start, segment.end, options.geometry_tolerance, nullptr);
                    for (const double s : logical_samples)
                    {
                        const double t = edge_lane.outer_border.get(s);
                        osi3::LogicalLaneBoundary::LogicalBoundaryPoint* point = logical->add_boundary_line();
                        SetVector(road.get_surface_pt(s, t), point->mutable_position());
                        point->set_s_position(s);
                        point->set_t_position(t);
                    }
                    edge_to_boundaries[edge_key].push_back(piece);
                }
            }
        }
    }

    // Physical and logical lanes use one object per non-zero OpenDRIVE lane in
    // each lane section. add_* is deliberately inside the innermost loop.
    for (const auto& id_road : map.id_to_road)
    {
        const Road& road = id_road.second;
        for (const auto& s_section : road.s_to_lanesection)
        {
            const LaneSection& section = s_section.second;
            const double section_end = road.get_lanesection_end(section);
            for (const auto& id_lane : section.id_to_lane)
            {
                const Lane& lane = id_lane.second;
                if (lane.id == 0 || !(section_end > section.s0))
                    continue;
                const LaneKey key(road.id, section.s0, lane.id);
                const std::uint64_t physical_lane_id = registry.Get(LaneKeyString("physical-lane", key));
                const std::uint64_t logical_lane_id = registry.Get(LaneKeyString("logical-lane", key));
                const auto beginning = begin_connections.find(key);
                const auto ending = end_connections.find(key);
                const std::size_t predecessor_count = beginning == begin_connections.end() ? 0U : beginning->second.size();
                const std::size_t successor_count = ending == end_connections.end() ? 0U : ending->second.size();
                const bool intersection_lane = !road.junction.empty() && road.junction != "-1";

                osi3::Lane* physical = static_ground_truth_.add_lane();
                physical->mutable_id()->set_value(physical_lane_id);
                physical->mutable_classification()->set_type(
                    intersection_lane
                        ? osi3::Lane::Classification::TYPE_INTERSECTION
                        : (IsPhysicallyDrivingLane(lane.type)
                               ? osi3::Lane::Classification::TYPE_DRIVING
                               : osi3::Lane::Classification::TYPE_NONDRIVING));
                physical->mutable_classification()->set_subtype(PhysicalLaneSubtype(lane.type));
                AddOpenDriveLaneReference(key, physical->add_source_reference());

                if (!intersection_lane && IsPhysicallyDrivingLane(lane.type) &&
                    predecessor_count * successor_count <= 1U)
                {
                    std::set<double> samples = road.approximate_lane_border_linear(
                        lane, section.s0, section_end, options.geometry_tolerance, true);
                    const Lane& inner = section.id_to_lane.at(next_towards_zero(lane.id));
                    const std::set<double> inner_samples = road.approximate_lane_border_linear(
                        inner, section.s0, section_end, options.geometry_tolerance, true);
                    samples.insert(inner_samples.begin(), inner_samples.end());
                    for (const double s : samples)
                    {
                        osi3::Vector3d* point = physical->mutable_classification()->add_centerline();
                        SetVector(road.get_surface_pt(s, LaneMidT(section, lane, s)), point);
                    }
                    const bool driving_in_increasing_s = road.left_hand_traffic ? lane.id > 0 : lane.id < 0;
                    physical->mutable_classification()->set_centerline_is_driving_direction(driving_in_increasing_s);
                }

                const int left_lane_id = AdjacentLaneId(section, lane.id, true);
                const int right_lane_id = AdjacentLaneId(section, lane.id, false);
                const auto left_lane = section.id_to_lane.find(left_lane_id);
                const auto right_lane = section.id_to_lane.find(right_lane_id);
                if (!intersection_lane && left_lane != section.id_to_lane.end() &&
                    left_lane_id != 0)
                {
                    const LaneKey adjacent(road.id, section.s0, left_lane_id);
                    physical->mutable_classification()->add_left_adjacent_lane_id()->set_value(
                        registry.Get(LaneKeyString("physical-lane", adjacent)));
                }
                if (!intersection_lane && right_lane != section.id_to_lane.end() &&
                    right_lane_id != 0)
                {
                    const LaneKey adjacent(road.id, section.s0, right_lane_id);
                    physical->mutable_classification()->add_right_adjacent_lane_id()->set_value(
                        registry.Get(LaneKeyString("physical-lane", adjacent)));
                }

                const int left_edge_id = lane.id > 0 ? lane.id : lane.id + 1;
                const int right_edge_id = lane.id > 0 ? lane.id - 1 : lane.id;
                const std::vector<BoundaryPiece>& left_boundaries =
                    edge_to_boundaries.at(EdgeKeyString(road.id, section.s0,
                                                        left_edge_id));
                const std::vector<BoundaryPiece>& right_boundaries =
                    edge_to_boundaries.at(EdgeKeyString(road.id, section.s0,
                                                        right_edge_id));
                if (intersection_lane)
                {
                    std::set<std::uint64_t> free_boundary_ids;
                    for (const BoundaryPiece& boundary : left_boundaries)
                        free_boundary_ids.insert(boundary.physical_ids.begin(),
                                                 boundary.physical_ids.end());
                    for (const BoundaryPiece& boundary : right_boundaries)
                        free_boundary_ids.insert(boundary.physical_ids.begin(),
                                                 boundary.physical_ids.end());
                    for (const std::uint64_t id : free_boundary_ids)
                        physical->mutable_classification()
                            ->add_free_lane_boundary_id()
                            ->set_value(id);
                }
                else
                {
                    for (const BoundaryPiece& boundary : left_boundaries)
                        for (const std::uint64_t id : boundary.physical_ids)
                            physical->mutable_classification()
                                ->add_left_lane_boundary_id()
                                ->set_value(id);
                    for (const BoundaryPiece& boundary : right_boundaries)
                        for (const std::uint64_t id : boundary.physical_ids)
                            physical->mutable_classification()
                                ->add_right_lane_boundary_id()
                                ->set_value(id);
                }

                if (predecessor_count != 0U && successor_count != 0U)
                {
                    for (const LaneConnectionTarget& predecessor : beginning->second)
                        for (const LaneConnectionTarget& successor : ending->second)
                        {
                            osi3::Lane::Classification::LanePairing* pairing = physical->mutable_classification()->add_lane_pairing();
                            pairing->mutable_antecessor_lane_id()->set_value(registry.Get(LaneKeyString("physical-lane", predecessor.lane)));
                            pairing->mutable_successor_lane_id()->set_value(registry.Get(LaneKeyString("physical-lane", successor.lane)));
                        }
                }

                osi3::LogicalLane* logical = static_ground_truth_.add_logical_lane();
                logical->mutable_id()->set_value(logical_lane_id);
                logical->set_type(LogicalLaneType(lane.type));
                AddOpenDriveLaneReference(key, logical->add_source_reference());
                logical->mutable_reference_line_id()->set_value(registry.Get("reference-line/" + road.id));
                logical->set_start_s(section.s0);
                logical->set_end_s(section_end);
                const bool driving_in_increasing_s = road.left_hand_traffic ? lane.id > 0 : lane.id < 0;
                logical->set_move_direction(lane.type == "bidirectional"
                                                ? osi3::LogicalLane::MOVE_DIRECTION_BOTH_ALLOWED
                                                : (driving_in_increasing_s ? osi3::LogicalLane::MOVE_DIRECTION_INCREASING_S
                                                                           : osi3::LogicalLane::MOVE_DIRECTION_DECREASING_S));
                logical->set_street_name(road.name);
                if (HasPhysicalLaneCorrespondence(lane.type))
                {
                    osi3::LogicalLane::PhysicalLaneReference* physical_reference = logical->add_physical_lane_reference();
                    physical_reference->mutable_physical_lane_id()->set_value(physical_lane_id);
                    physical_reference->set_start_s(section.s0);
                    physical_reference->set_end_s(section_end);
                }

                if (left_lane != section.id_to_lane.end() && left_lane_id != 0)
                {
                    const LaneKey adjacent(road.id, section.s0, left_lane_id);
                    osi3::LogicalLane::LaneRelation* relation = logical->add_left_adjacent_lane();
                    relation->mutable_other_lane_id()->set_value(registry.Get(LaneKeyString("logical-lane", adjacent)));
                    relation->set_start_s(section.s0);
                    relation->set_end_s(section_end);
                    relation->set_start_s_other(section.s0);
                    relation->set_end_s_other(section_end);
                }
                if (right_lane != section.id_to_lane.end() && right_lane_id != 0)
                {
                    const LaneKey adjacent(road.id, section.s0, right_lane_id);
                    osi3::LogicalLane::LaneRelation* relation = logical->add_right_adjacent_lane();
                    relation->mutable_other_lane_id()->set_value(registry.Get(LaneKeyString("logical-lane", adjacent)));
                    relation->set_start_s(section.s0);
                    relation->set_end_s(section_end);
                    relation->set_start_s_other(section.s0);
                    relation->set_end_s_other(section_end);
                }
                for (const BoundaryPiece& boundary : edge_to_boundaries.at(EdgeKeyString(road.id, section.s0, left_edge_id)))
                    logical->add_left_boundary_id()->set_value(boundary.logical_id);
                for (const BoundaryPiece& boundary : edge_to_boundaries.at(EdgeKeyString(road.id, section.s0, right_edge_id)))
                    logical->add_right_boundary_id()->set_value(boundary.logical_id);

                if (beginning != begin_connections.end())
                {
                    for (const LaneConnectionTarget& predecessor : beginning->second)
                    {
                        osi3::LogicalLane::LaneConnection* connection = logical->add_predecessor_lane();
                        connection->mutable_other_lane_id()->set_value(registry.Get(LaneKeyString("logical-lane", predecessor.lane)));
                        connection->set_at_begin_of_other_lane(predecessor.at_begin);
                    }
                }
                if (ending != end_connections.end())
                {
                    for (const LaneConnectionTarget& successor : ending->second)
                    {
                        osi3::LogicalLane::LaneConnection* connection = logical->add_successor_lane();
                        connection->mutable_other_lane_id()->set_value(registry.Get(LaneKeyString("logical-lane", successor.lane)));
                        connection->set_at_begin_of_other_lane(successor.at_begin);
                    }
                }
            }
        }
    }

    if (options.include_static_traffic_signs)
    {
        for (const auto& id_road : map.id_to_road)
        {
            const Road& road = id_road.second;
            for (const auto& id_signal : road.id_to_signal)
            {
                const RoadSignal& signal = id_signal.second;
                // An OpenDRIVE dynamic signal is a signal head/controller
                // reference. OSI TrafficLight is one bulb with runtime state.
                if (IsDynamicSignal(signal) || !(signal.width > 0.0) || !(signal.height > 0.0))
                    continue;

                osi3::TrafficSign* output = static_ground_truth_.add_traffic_sign();
                output->mutable_id()->set_value(registry.Get("traffic-sign/" + road.id + "/" + signal.id));
                AddOpenDriveSignalReference(signal, output->add_source_reference());
                osi3::TrafficSign::MainSign* main = output->mutable_main_sign();
                osi3::BaseStationary* base = main->mutable_base();
                base->mutable_dimension()->set_length(options.traffic_sign_depth);
                base->mutable_dimension()->set_width(signal.width);
                base->mutable_dimension()->set_height(signal.height);

                Vec3D e_s, e_t, e_h;
                const Vec3D origin = road.get_xyz(signal.s0, signal.t0, signal.zOffset, &e_s, &e_t, &e_h);
                const Mat3D road_matrix{{{e_s[0], e_t[0], e_h[0]}, {e_s[1], e_t[1], e_h[1]}, {e_s[2], e_t[2], e_h[2]}}};
                const double direction_flip = signal.orientation == "-" ? kPi : 0.0;
                const Mat3D local_matrix = EulerAnglesToMatrix<double>(signal.roll, signal.pitch, signal.hOffset + direction_flip);
                const Mat3D orientation_matrix = Multiply(road_matrix, local_matrix);
                const Vec3D centre = add(origin, MatVecMultiplication(orientation_matrix, Vec3D{0.0, 0.0, 0.5 * signal.height}));
                SetVector(centre, base->mutable_position());
                SetOrientation(MatrixToEuler(orientation_matrix), base->mutable_orientation());

                osi3::TrafficSign::MainSign::Classification* classification = main->mutable_classification();
                classification->set_variability(osi3::TrafficSign::VARIABILITY_FIXED);
                classification->set_type(osi3::TrafficSign::MainSign::Classification::TYPE_OTHER);
                classification->set_is_out_of_service(false);
                if (!signal.country.empty())
                    classification->set_country(signal.country);
                const std::string country_revision = signal.xml_node.attribute("countryRevision").as_string("");
                if (!country_revision.empty())
                    classification->set_country_revision(country_revision);
                if (!signal.type.empty() && signal.type != "none")
                    classification->set_code(signal.type);
                if (!signal.subtype.empty() && signal.subtype != "none")
                    classification->set_sub_code(signal.subtype);
                if (signal.xml_node.attribute("value"))
                {
                    classification->mutable_value()->set_value(signal.value);
                    classification->mutable_value()->set_value_unit(SignUnit(signal.unit));
                }
                if (!signal.text.empty() && signal.text != "none")
                    classification->mutable_value()->set_text(signal.text);

                const double lane_section_s = road.get_lanesection_s0(signal.s0);
                const auto section_iter = road.s_to_lanesection.find(lane_section_s);
                if (section_iter == road.s_to_lanesection.end())
                    continue;
                const LaneSection& section = section_iter->second;
                for (const auto& lane_entry : section.id_to_lane)
                {
                    if (!SignalAppliesToLane(road, signal, lane_entry.second))
                        continue;
                    const LaneKey lane_key(road.id, section.s0, lane_entry.first);
                    classification->add_assigned_lane_id()->set_value(
                        registry.Get(LaneKeyString("physical-lane", lane_key)));
                    osi3::LogicalLaneAssignment* assignment =
                        classification->add_logical_lane_assignment();
                    assignment->mutable_assigned_lane_id()->set_value(
                        registry.Get(LaneKeyString("logical-lane", lane_key)));
                    assignment->set_s_position(signal.s0);
                    assignment->set_t_position(0.0);
                    assignment->set_angle_to_lane(0.0);
                }
            }
        }
    }

    stable_ids_ = registry.Entries();
}

osi3::MovingObject OsiGroundTruthBuilder::PopulateHostMovingObject(const HostVehicleState& state) const
{
    if (state.id > kDynamicIdNamespaceEnd)
        throw std::invalid_argument("host vehicle ID must be in the runtime (lower-half) namespace");
    RequireFinite(state.geometry.dimension, "host vehicle dimension");
    if (state.geometry.dimension.x <= 0.0 || state.geometry.dimension.y <= 0.0 || state.geometry.dimension.z <= 0.0)
        throw std::invalid_argument("host vehicle dimensions must be positive");
    RequireFinite(state.geometry.bbcenter_to_rear, "bbcenter_to_rear");
    RequireFinite(state.geometry.bbcenter_to_front, "bbcenter_to_front");
    if (!std::isfinite(state.geometry.ground_clearance) || state.geometry.ground_clearance < 0.0 ||
        state.geometry.ground_clearance > state.geometry.dimension.z)
        throw std::invalid_argument("host ground_clearance must be finite and within the bounding-box height");
    if (state.geometry.number_wheels == 0)
        throw std::invalid_argument("host number_wheels must be positive");
    if (state.geometry.vehicle_type == osi3::MovingObject::VehicleClassification::TYPE_UNKNOWN ||
        state.geometry.vehicle_role == osi3::MovingObject::VehicleClassification::ROLE_UNKNOWN)
        throw std::invalid_argument("host vehicle type and role must not be UNKNOWN in GroundTruth");
    RequireFinite(state.ground_truth.position, "ground-truth position");
    RequireFinite(state.ground_truth.orientation, "ground-truth orientation");
    RequireFinite(state.ground_truth.velocity, "ground-truth velocity");
    RequireFinite(state.ground_truth.acceleration, "ground-truth acceleration");
    RequireFinite(state.ground_truth.orientation_rate, "ground-truth orientation rate");
    RequireFinite(state.ground_truth.orientation_acceleration, "ground-truth orientation acceleration");

    osi3::MovingObject output;
    output.mutable_id()->set_value(state.id);
    output.set_type(osi3::MovingObject::TYPE_VEHICLE);
    osi3::BaseMoving* base = output.mutable_base();
    base->mutable_dimension()->set_length(state.geometry.dimension.x);
    base->mutable_dimension()->set_width(state.geometry.dimension.y);
    base->mutable_dimension()->set_height(state.geometry.dimension.z);
    SetVector(state.ground_truth.position, base->mutable_position());
    SetOrientation(state.ground_truth.orientation, base->mutable_orientation());
    SetVector(state.ground_truth.velocity, base->mutable_velocity());
    SetVector(state.ground_truth.acceleration, base->mutable_acceleration());
    SetOrientation(state.ground_truth.orientation_rate, base->mutable_orientation_rate());
    SetOrientation(state.ground_truth.orientation_acceleration, base->mutable_orientation_acceleration());

    osi3::MovingObject::VehicleAttributes* attributes = output.mutable_vehicle_attributes();
    attributes->set_number_wheels(state.geometry.number_wheels);
    SetVector(state.geometry.bbcenter_to_rear, attributes->mutable_bbcenter_to_rear());
    SetVector(state.geometry.bbcenter_to_front, attributes->mutable_bbcenter_to_front());
    attributes->set_ground_clearance(state.geometry.ground_clearance);
    osi3::MovingObject::VehicleClassification* classification = output.mutable_vehicle_classification();
    classification->set_type(state.geometry.vehicle_type);
    classification->set_role(state.geometry.vehicle_role);
    classification->set_has_trailer(false);
    return output;
}

osi3::HostVehicleData OsiGroundTruthBuilder::BuildHostVehicleData(const HostVehicleState& state) const
{
    // Also validates the shared ID, dimensions, enums and finite truth state.
    (void)PopulateHostMovingObject(state);
    osi3::HostVehicleData output;
    SetVersion(output.mutable_version());
    SetTimestamp(state.timestamp, output.mutable_timestamp());
    output.mutable_host_vehicle_id()->set_value(state.id);

    if (state.planned_route.is_set)
    {
        const osi3::Route& route = state.planned_route.value;
        RequireFiniteNumbers(route, "planned route");
        if (!route.has_route_id() || !route.route_id().has_value() || route.route_id().value() == kInvalidOsiId)
            throw std::invalid_argument("planned route requires a valid route_id");

        if (route.route_segment_size() == 0)
            throw std::invalid_argument("planned route must contain at least one route_segment");

        std::map<std::uint64_t, const osi3::LogicalLane*> logical_lanes;
        for (const osi3::LogicalLane& lane : static_ground_truth_.logical_lane())
        {
            if (lane.has_id() && lane.id().has_value())
                logical_lanes.emplace(lane.id().value(), &lane);
        }

        std::vector<std::vector<ValidatedRouteLaneSegment>> validated_segments;
        validated_segments.reserve(static_cast<std::size_t>(route.route_segment_size()));
        for (const osi3::Route::RouteSegment& segment : route.route_segment())
        {
            if (segment.lane_segment_size() == 0)
                throw std::invalid_argument("planned route contains an empty route_segment");

            std::vector<ValidatedRouteLaneSegment> validated_lanes;
            validated_lanes.reserve(static_cast<std::size_t>(segment.lane_segment_size()));
            std::set<std::uint64_t> segment_lane_ids;
            for (const osi3::Route::LogicalLaneSegment& lane_segment : segment.lane_segment())
            {
                if (!lane_segment.has_logical_lane_id() || !lane_segment.logical_lane_id().has_value())
                    throw std::invalid_argument("planned route lane_segment requires logical_lane_id");
                const std::uint64_t lane_id = lane_segment.logical_lane_id().value();
                const auto lane = logical_lanes.find(lane_id);
                if (lane == logical_lanes.end())
                    throw std::invalid_argument("planned route logical_lane_id does not refer to this builder's static map");
                if (!segment_lane_ids.insert(lane_id).second)
                    throw std::invalid_argument("planned route contains the same LogicalLane more than once in one route_segment");
                if ((lane_segment.has_start_s() && !std::isfinite(lane_segment.start_s())) ||
                    (lane_segment.has_end_s() && !std::isfinite(lane_segment.end_s())))
                    throw std::invalid_argument("planned route lane_segment s values must be finite");

                const double start_s = lane_segment.has_start_s() ? lane_segment.start_s()
                                                                  : lane->second->start_s();
                const double end_s = lane_segment.has_end_s() ? lane_segment.end_s()
                                                              : lane->second->end_s();
                if (start_s < lane->second->start_s() ||
                    start_s > lane->second->end_s())
                    throw std::invalid_argument("planned route lane_segment start_s lies outside its LogicalLane");
                if (end_s < lane->second->start_s() ||
                    end_s > lane->second->end_s())
                    throw std::invalid_argument("planned route lane_segment end_s lies outside its LogicalLane");
                if (std::abs(end_s - start_s) <= kRouteConnectivityTolerance)
                    throw std::invalid_argument("planned route lane_segment must have non-zero length");
                validated_lanes.push_back({lane->second, start_s, end_s});
            }
            RequireConnectedRouteSegment(validated_lanes);
            if (!validated_segments.empty())
                RequireConnectedRouteSegments(validated_segments.back(), validated_lanes);
            validated_segments.push_back(std::move(validated_lanes));
        }
        output.mutable_route()->CopyFrom(route);
    }

    const OnboardLocalizationState& localization = state.onboard_localization;
    if (localization.position.is_set || localization.orientation.is_set || localization.geodetic_longitude_latitude_altitude.is_set)
    {
        osi3::HostVehicleData::VehicleLocalization* target = output.mutable_vehicle_localization();
        if (localization.position.is_set)
        {
            RequireFinite(localization.position.value, "onboard localization position");
            SetVector(localization.position.value, target->mutable_position());
        }
        if (localization.orientation.is_set)
        {
            RequireFinite(localization.orientation.value, "onboard localization orientation");
            SetOrientation(localization.orientation.value, target->mutable_orientation());
        }
        if (localization.geodetic_longitude_latitude_altitude.is_set)
        {
            const Vector3& geodetic = localization.geodetic_longitude_latitude_altitude.value;
            RequireFinite(geodetic, "onboard geodetic position");
            if (geodetic.x < -180.0 || geodetic.x > 180.0 || geodetic.y < -90.0 || geodetic.y > 90.0 || geodetic.z < -300.0 ||
                geodetic.z > 10000.0)
                throw std::invalid_argument("onboard geodetic position is outside OSI/WGS84 ranges");
            target->mutable_geodetic_position()->set_longitude(geodetic.x);
            target->mutable_geodetic_position()->set_latitude(geodetic.y);
            target->mutable_geodetic_position()->set_altitude(geodetic.z);
        }
    }

    const OnboardMotionState& motion = state.onboard_motion;
    if (motion.position.is_set || motion.orientation.is_set || motion.velocity.is_set || motion.orientation_rate.is_set || motion.acceleration.is_set ||
        motion.current_curvature.is_set)
    {
        osi3::HostVehicleData::VehicleMotion* target = output.mutable_vehicle_motion();
        if (motion.position.is_set)
        {
            RequireFinite(motion.position.value, "onboard rear-axle position");
            SetVector(motion.position.value, target->mutable_position());
        }
        if (motion.orientation.is_set)
        {
            RequireFinite(motion.orientation.value, "onboard motion orientation");
            SetOrientation(motion.orientation.value, target->mutable_orientation());
        }
        if (motion.velocity.is_set)
        {
            RequireFinite(motion.velocity.value, "onboard velocity");
            SetVector(motion.velocity.value, target->mutable_velocity());
        }
        if (motion.orientation_rate.is_set)
        {
            RequireFinite(motion.orientation_rate.value, "onboard orientation rate");
            SetOrientation(motion.orientation_rate.value, target->mutable_orientation_rate());
        }
        if (motion.acceleration.is_set)
        {
            RequireFinite(motion.acceleration.value, "onboard acceleration");
            SetVector(motion.acceleration.value, target->mutable_acceleration());
        }
        if (motion.current_curvature.is_set)
        {
            if (!std::isfinite(motion.current_curvature.value))
                throw std::invalid_argument("onboard curvature must be finite");
            target->set_current_curvature(motion.current_curvature.value);
        }
    }

    if (state.curb_weight.is_set || state.operating_state.is_set)
    {
        osi3::HostVehicleData::VehicleBasics* basics = output.mutable_vehicle_basics();
        if (state.curb_weight.is_set)
        {
            if (!std::isfinite(state.curb_weight.value) || state.curb_weight.value <= 0.0)
                throw std::invalid_argument("curb weight must be finite and positive");
            basics->set_curb_weight(state.curb_weight.value);
        }
        if (state.operating_state.is_set)
        {
            if (state.operating_state.value == osi3::HostVehicleData::VehicleBasics::OPERATING_STATE_UNKNOWN)
                throw std::invalid_argument("operating state must not be UNKNOWN when supplied");
            basics->set_operating_state(state.operating_state.value);
        }
    }
    if (state.acceleration_pedal.is_set || state.clutch_pedal.is_set || state.transmission_gear.is_set)
    {
        osi3::HostVehicleData::VehiclePowertrain* powertrain = output.mutable_vehicle_powertrain();
        if (state.acceleration_pedal.is_set)
        {
            if (!std::isfinite(state.acceleration_pedal.value) || state.acceleration_pedal.value < 0.0 || state.acceleration_pedal.value > 1.0)
                throw std::invalid_argument("acceleration pedal must be in [0, 1]");
            powertrain->set_pedal_position_acceleration(state.acceleration_pedal.value);
        }
        if (state.clutch_pedal.is_set)
        {
            if (!std::isfinite(state.clutch_pedal.value) || state.clutch_pedal.value < 0.0 || state.clutch_pedal.value > 1.0)
                throw std::invalid_argument("clutch pedal must be in [0, 1]");
            powertrain->set_pedal_position_clutch(state.clutch_pedal.value);
        }
        if (state.transmission_gear.is_set)
            powertrain->set_gear_transmission(state.transmission_gear.value);
    }
    if (state.brake_pedal.is_set)
    {
        if (!std::isfinite(state.brake_pedal.value) || state.brake_pedal.value < 0.0 || state.brake_pedal.value > 1.0)
            throw std::invalid_argument("brake pedal must be in [0, 1]");
        output.mutable_vehicle_brake_system()->set_pedal_position_brake(state.brake_pedal.value);
    }
    if (state.steering_wheel_angle.is_set || state.steering_wheel_angular_speed.is_set || state.steering_wheel_torque.is_set)
    {
        osi3::VehicleSteeringWheel* wheel = output.mutable_vehicle_steering()->mutable_vehicle_steering_wheel();
        if (state.steering_wheel_angle.is_set)
        {
            if (!std::isfinite(state.steering_wheel_angle.value))
                throw std::invalid_argument("steering wheel angle must be finite");
            wheel->set_angle(state.steering_wheel_angle.value);
        }
        if (state.steering_wheel_angular_speed.is_set)
        {
            if (!std::isfinite(state.steering_wheel_angular_speed.value))
                throw std::invalid_argument("steering wheel angular speed must be finite");
            wheel->set_angular_speed(state.steering_wheel_angular_speed.value);
        }
        if (state.steering_wheel_torque.is_set)
        {
            if (!std::isfinite(state.steering_wheel_torque.value))
                throw std::invalid_argument("steering wheel torque must be finite");
            wheel->set_torque(state.steering_wheel_torque.value);
        }
    }
    RequireFiniteNumbers(output, "HostVehicleData");
    return output;
}

osi3::GroundTruth OsiGroundTruthBuilder::BuildGroundTruth(const GroundTruthFrame& frame) const
{
    osi3::GroundTruth output = static_ground_truth_;
    SetVersion(output.mutable_version());
    SetTimestamp(frame.host_vehicle.timestamp, output.mutable_timestamp());
    output.mutable_host_vehicle_id()->set_value(frame.host_vehicle.id);
    *output.add_moving_object() = PopulateHostMovingObject(frame.host_vehicle);
    CopyMessages(frame.other_moving_objects, output.mutable_moving_object());
    CopyMessages(frame.runtime_stationary_objects, output.mutable_stationary_object());
    CopyMessages(frame.runtime_traffic_signs, output.mutable_traffic_sign());
    CopyMessages(frame.runtime_traffic_lights, output.mutable_traffic_light());
    CopyMessages(frame.runtime_road_markings, output.mutable_road_marking());

    std::map<std::uint64_t, std::string> ids;
    for (const auto& pair : stable_ids_)
        RegisterId(pair.second, "static map", &ids);
    for (const osi3::MovingObject& item : output.moving_object())
        RegisterId(RequireRuntimeId(item, "MovingObject"), "MovingObject", &ids);
    for (const osi3::StationaryObject& item : frame.runtime_stationary_objects)
        RegisterId(RequireRuntimeId(item, "StationaryObject"), "StationaryObject", &ids);
    for (const osi3::TrafficSign& item : frame.runtime_traffic_signs)
        RegisterId(RequireRuntimeId(item, "TrafficSign"), "TrafficSign", &ids);
    for (const osi3::TrafficLight& item : frame.runtime_traffic_lights)
        RegisterId(RequireRuntimeId(item, "TrafficLight"), "TrafficLight", &ids);
    for (const osi3::RoadMarking& item : frame.runtime_road_markings)
        RegisterId(RequireRuntimeId(item, "RoadMarking"), "RoadMarking", &ids);

    std::set<std::uint64_t> physical_lane_ids;
    std::set<std::uint64_t> logical_lane_ids;
    for (const osi3::Lane& lane : static_ground_truth_.lane())
        if (lane.has_id() && lane.id().has_value())
            physical_lane_ids.insert(lane.id().value());
    for (const osi3::LogicalLane& lane : static_ground_truth_.logical_lane())
        if (lane.has_id() && lane.id().has_value())
            logical_lane_ids.insert(lane.id().value());

    std::set<std::uint64_t> moving_ids;
    for (const osi3::MovingObject& item : output.moving_object())
    {
        moving_ids.insert(item.id().value());
        if (!item.has_base() || !item.base().has_dimension())
            throw std::invalid_argument("runtime MovingObject must provide a bounding-box dimension");
        RequirePositiveDimension(item.base().dimension(), "MovingObject");
        if (!item.has_type() || item.type() == osi3::MovingObject::TYPE_UNKNOWN)
            throw std::invalid_argument("runtime MovingObject type must not be UNKNOWN");
        if (item.type() == osi3::MovingObject::TYPE_VEHICLE &&
            (!item.has_vehicle_attributes() || !item.has_vehicle_classification() ||
             item.vehicle_classification().type() == osi3::MovingObject::VehicleClassification::TYPE_UNKNOWN ||
             item.vehicle_classification().role() == osi3::MovingObject::VehicleClassification::ROLE_UNKNOWN))
            throw std::invalid_argument("runtime vehicle requires attributes and non-UNKNOWN vehicle type/role");
    }
    if (moving_ids.count(frame.host_vehicle.id) == 0)
        throw std::logic_error("GroundTruth host_vehicle_id does not refer to a MovingObject");

    for (const osi3::StationaryObject& item : frame.runtime_stationary_objects)
    {
        if (!item.has_base() || !item.base().has_dimension() || !item.has_classification() ||
            item.classification().type() == osi3::StationaryObject::Classification::TYPE_UNKNOWN)
            throw std::invalid_argument("runtime StationaryObject requires positive dimensions and a non-UNKNOWN classification");
        RequirePositiveDimension(item.base().dimension(), "StationaryObject");
        if ((item.classification().has_material() &&
             item.classification().material() == osi3::StationaryObject::Classification::MATERIAL_UNKNOWN) ||
            (item.classification().has_density() && item.classification().density() == osi3::StationaryObject::Classification::DENSITY_UNKNOWN))
            throw std::invalid_argument("runtime StationaryObject material/density must not be UNKNOWN when supplied");
    }
    for (const osi3::TrafficSign& item : frame.runtime_traffic_signs)
    {
        if (!item.has_main_sign() || !item.main_sign().has_base() || !item.main_sign().base().has_dimension() ||
            !item.main_sign().has_classification() ||
            item.main_sign().classification().type() == osi3::TrafficSign::MainSign::Classification::TYPE_UNKNOWN ||
            item.main_sign().classification().variability() == osi3::TrafficSign::VARIABILITY_UNKNOWN)
            throw std::invalid_argument("runtime TrafficSign requires positive dimensions and non-UNKNOWN type/variability");
        RequirePositiveDimension(item.main_sign().base().dimension(), "TrafficSign");
        RequireKnownLaneAssignments(item.main_sign().classification(),
                                    physical_lane_ids,
                                    logical_lane_ids,
                                    "runtime TrafficSign main sign");
        for (const osi3::TrafficSign::SupplementarySign& supplementary : item.supplementary_sign())
        {
            if (supplementary.has_classification())
            {
                RequireKnownLaneAssignments(supplementary.classification(),
                                            physical_lane_ids,
                                            logical_lane_ids,
                                            "runtime TrafficSign supplementary sign");
                for (const osi3::TrafficSign::SupplementarySign::Classification::Arrow& arrow :
                     supplementary.classification().arrow())
                    for (const osi3::Identifier& id : arrow.lane_id())
                        RequireKnownLaneId(id, physical_lane_ids,
                                           "runtime TrafficSign supplementary arrow");
            }
        }
    }
    for (const osi3::TrafficLight& item : frame.runtime_traffic_lights)
    {
        if (!item.has_classification() || item.classification().color() == osi3::TrafficLight::Classification::COLOR_UNKNOWN ||
            item.classification().icon() == osi3::TrafficLight::Classification::ICON_UNKNOWN ||
            item.classification().mode() == osi3::TrafficLight::Classification::MODE_UNKNOWN)
            throw std::invalid_argument("runtime TrafficLight must provide non-UNKNOWN color, icon and mode for its bulb");
        if (!item.has_base() || !item.base().has_dimension())
            throw std::invalid_argument("runtime TrafficLight must provide a positive bulb dimension");
        RequirePositiveDimension(item.base().dimension(), "TrafficLight");
        RequireKnownLaneAssignments(item.classification(),
                                    physical_lane_ids,
                                    logical_lane_ids,
                                    "runtime TrafficLight");
    }
    for (const osi3::RoadMarking& item : frame.runtime_road_markings)
    {
        if (!item.has_base() || !item.base().has_dimension() || !item.has_classification() ||
            item.classification().type() == osi3::RoadMarking::Classification::TYPE_UNKNOWN ||
            (item.classification().has_monochrome_color() &&
             item.classification().monochrome_color() == osi3::RoadMarking::Classification::COLOR_UNKNOWN))
            throw std::invalid_argument("runtime RoadMarking requires positive dimensions and a non-UNKNOWN classification");
        RequirePositiveDimension(item.base().dimension(), "RoadMarking");
        RequireKnownLaneAssignments(item.classification(),
                                    physical_lane_ids,
                                    logical_lane_ids,
                                    "runtime RoadMarking");
    }
    RequireFiniteNumbers(output, "GroundTruth");
    return output;
}

std::uint64_t OsiGroundTruthBuilder::PhysicalLaneId(const LaneKey& key) const
{
    const std::string target = LaneKeyString("physical-lane", key);
    const auto iter = std::lower_bound(stable_ids_.begin(), stable_ids_.end(), target, [](const auto& pair, const std::string& value) {
        return pair.first < value;
    });
    if (iter == stable_ids_.end() || iter->first != target)
        throw std::out_of_range("OpenDRIVE lane is not present in the OSI physical-lane map");
    return iter->second;
}

std::uint64_t OsiGroundTruthBuilder::LogicalLaneId(const LaneKey& key) const
{
    const std::string target = LaneKeyString("logical-lane", key);
    const auto iter = std::lower_bound(stable_ids_.begin(), stable_ids_.end(), target, [](const auto& pair, const std::string& value) {
        return pair.first < value;
    });
    if (iter == stable_ids_.end() || iter->first != target)
        throw std::out_of_range("OpenDRIVE lane is not present in the OSI logical-lane map");
    return iter->second;
}

} // namespace osi
} // namespace odr
