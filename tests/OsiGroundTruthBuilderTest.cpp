#include "OsiGroundTruthBuilder.h"

#include <cassert>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace
{

template<typename Message>
void AddIds(const google::protobuf::RepeatedPtrField<Message>& messages, std::set<std::uint64_t>* ids)
{
    for (const Message& message : messages)
    {
        assert(message.has_id() && message.id().has_value());
        assert(message.id().value() != UINT64_MAX);
        assert(ids->insert(message.id().value()).second);
    }
}

void CheckMapReferences(const osi3::GroundTruth& ground_truth)
{
    std::set<std::uint64_t> all_ids;
    AddIds(ground_truth.stationary_object(), &all_ids);
    AddIds(ground_truth.moving_object(), &all_ids);
    AddIds(ground_truth.traffic_sign(), &all_ids);
    AddIds(ground_truth.traffic_light(), &all_ids);
    AddIds(ground_truth.road_marking(), &all_ids);
    AddIds(ground_truth.lane_boundary(), &all_ids);
    AddIds(ground_truth.lane(), &all_ids);
    AddIds(ground_truth.reference_line(), &all_ids);
    AddIds(ground_truth.logical_lane_boundary(), &all_ids);
    AddIds(ground_truth.logical_lane(), &all_ids);

    std::set<std::uint64_t> lanes;
    std::set<std::uint64_t> boundaries;
    std::set<std::uint64_t> reference_lines;
    std::set<std::uint64_t> logical_boundaries;
    std::set<std::uint64_t> logical_lanes;
    std::map<std::uint64_t, const osi3::LogicalLane*> logical_lane_by_id;
    for (const auto& item : ground_truth.lane()) lanes.insert(item.id().value());
    for (const auto& item : ground_truth.lane_boundary()) boundaries.insert(item.id().value());
    for (const auto& item : ground_truth.reference_line()) reference_lines.insert(item.id().value());
    for (const auto& item : ground_truth.logical_lane_boundary()) logical_boundaries.insert(item.id().value());
    for (const auto& item : ground_truth.logical_lane())
    {
        logical_lanes.insert(item.id().value());
        logical_lane_by_id.emplace(item.id().value(), &item);
    }

    assert(ground_truth.has_host_vehicle_id());
    bool host_exists = false;
    for (const auto& item : ground_truth.moving_object())
        host_exists = host_exists || item.id().value() == ground_truth.host_vehicle_id().value();
    assert(host_exists);

    for (const auto& lane : ground_truth.lane())
    {
        for (const auto& id : lane.classification().left_adjacent_lane_id()) assert(lanes.count(id.value()));
        for (const auto& id : lane.classification().right_adjacent_lane_id()) assert(lanes.count(id.value()));
        for (const auto& id : lane.classification().left_lane_boundary_id()) assert(boundaries.count(id.value()));
        for (const auto& id : lane.classification().right_lane_boundary_id()) assert(boundaries.count(id.value()));
        for (const auto& id : lane.classification().free_lane_boundary_id()) assert(boundaries.count(id.value()));
        for (const auto& point : lane.classification().centerline())
            assert(point.has_x() && point.has_y() && point.has_z());
        if (lane.classification().type() ==
            osi3::Lane::Classification::TYPE_INTERSECTION)
        {
            assert(lane.classification().centerline_size() == 0);
            assert(!lane.classification().has_centerline_is_driving_direction());
            assert(lane.classification().left_adjacent_lane_id_size() == 0);
            assert(lane.classification().right_adjacent_lane_id_size() == 0);
            assert(lane.classification().left_lane_boundary_id_size() == 0);
            assert(lane.classification().right_lane_boundary_id_size() == 0);
            assert(lane.classification().free_lane_boundary_id_size() > 0);
        }
        for (const auto& pairing : lane.classification().lane_pairing())
        {
            if (pairing.has_antecessor_lane_id()) assert(lanes.count(pairing.antecessor_lane_id().value()));
            if (pairing.has_successor_lane_id()) assert(lanes.count(pairing.successor_lane_id().value()));
        }
    }
    for (const auto& boundary : ground_truth.logical_lane_boundary())
    {
        assert(reference_lines.count(boundary.reference_line_id().value()));
        for (const auto& id : boundary.physical_boundary_id()) assert(boundaries.count(id.value()));
    }
    for (const auto& lane : ground_truth.logical_lane())
    {
        assert(reference_lines.count(lane.reference_line_id().value()));
        assert(lane.end_s() > lane.start_s());
        if (lane.type() == osi3::LogicalLane::TYPE_MEDIAN || lane.type() == osi3::LogicalLane::TYPE_CURB ||
            lane.type() == osi3::LogicalLane::TYPE_TRAM || lane.type() == osi3::LogicalLane::TYPE_RAIL)
            assert(lane.physical_lane_reference_size() == 0);
        else
        {
            // The current one-to-one OpenDRIVE mapping must cover the whole
            // LogicalLane, not merely point at an arbitrary physical subset.
            assert(lane.physical_lane_reference_size() == 1);
            const auto& reference = lane.physical_lane_reference(0);
            assert(std::abs(reference.start_s() - lane.start_s()) < 1e-9);
            assert(std::abs(reference.end_s() - lane.end_s()) < 1e-9);
        }
        for (const auto& ref : lane.physical_lane_reference())
        {
            assert(lanes.count(ref.physical_lane_id().value()));
            assert(ref.has_start_s() && ref.has_end_s());
            assert(ref.end_s() > ref.start_s());
            assert(ref.start_s() >= lane.start_s());
            assert(ref.end_s() <= lane.end_s());
        }
        for (const auto& id : lane.left_boundary_id()) assert(logical_boundaries.count(id.value()));
        for (const auto& id : lane.right_boundary_id()) assert(logical_boundaries.count(id.value()));
        for (const auto& rel : lane.left_adjacent_lane()) assert(logical_lanes.count(rel.other_lane_id().value()));
        for (const auto& rel : lane.right_adjacent_lane()) assert(logical_lanes.count(rel.other_lane_id().value()));
        for (const auto& rel : lane.predecessor_lane()) assert(logical_lanes.count(rel.other_lane_id().value()));
        for (const auto& rel : lane.successor_lane()) assert(logical_lanes.count(rel.other_lane_id().value()));

        for (const auto& rel : lane.predecessor_lane())
        {
            assert(rel.has_at_begin_of_other_lane());
            const osi3::LogicalLane& other = *logical_lane_by_id.at(rel.other_lane_id().value());
            const auto& reverse = rel.at_begin_of_other_lane() ? other.predecessor_lane() : other.successor_lane();
            bool reciprocal = false;
            for (const auto& candidate : reverse)
                reciprocal = reciprocal || (candidate.other_lane_id().value() == lane.id().value() &&
                                              candidate.has_at_begin_of_other_lane() && candidate.at_begin_of_other_lane());
            assert(reciprocal);
        }
        for (const auto& rel : lane.successor_lane())
        {
            assert(rel.has_at_begin_of_other_lane());
            const osi3::LogicalLane& other = *logical_lane_by_id.at(rel.other_lane_id().value());
            const auto& reverse = rel.at_begin_of_other_lane() ? other.predecessor_lane() : other.successor_lane();
            bool reciprocal = false;
            for (const auto& candidate : reverse)
                reciprocal = reciprocal || (candidate.other_lane_id().value() == lane.id().value() &&
                                              candidate.has_at_begin_of_other_lane() && !candidate.at_begin_of_other_lane());
            assert(reciprocal);
        }
    }
    for (const auto& sign : ground_truth.traffic_sign())
    {
        for (const auto& id : sign.main_sign().classification().assigned_lane_id()) assert(lanes.count(id.value()));
        for (const auto& assignment : sign.main_sign().classification().logical_lane_assignment())
            assert(logical_lanes.count(assignment.assigned_lane_id().value()));
    }
}

bool ContainsId(const google::protobuf::RepeatedPtrField<osi3::Identifier>& values, const std::uint64_t id)
{
    for (const osi3::Identifier& value : values)
        if (value.value() == id)
            return true;
    return false;
}

void CheckDrivingSideAndCenterAdjacency(const odr::OpenDriveMap& map,
                                        const odr::osi::OsiGroundTruthBuilder& builder,
                                        const osi3::GroundTruth& ground_truth)
{
    std::map<std::uint64_t, const osi3::Lane*> lanes;
    for (const osi3::Lane& lane : ground_truth.lane())
        lanes.emplace(lane.id().value(), &lane);

    for (const auto& id_road : map.id_to_road)
    {
        const odr::Road& road = id_road.second;
        for (const auto& s_section : road.s_to_lanesection)
        {
            const odr::LaneSection& section = s_section.second;
            for (const auto& id_lane : section.id_to_lane)
            {
                const odr::Lane& source_lane = id_lane.second;
                if (source_lane.id == 0)
                    continue;
                const odr::LaneKey key(road.id, section.s0, source_lane.id);
                const osi3::Lane& lane = *lanes.at(builder.PhysicalLaneId(key));
                const bool expected_intersection =
                    !road.junction.empty() && road.junction != "-1";
                assert((lane.classification().type() ==
                        osi3::Lane::Classification::TYPE_INTERSECTION) ==
                       expected_intersection);
                if (lane.classification().centerline_size() != 0)
                {
                    assert(lane.classification().has_centerline_is_driving_direction());
                    const bool expected = road.left_hand_traffic ? source_lane.id > 0 : source_lane.id < 0;
                    assert(lane.classification().centerline_is_driving_direction() == expected);
                }
            }

            const auto negative = section.id_to_lane.find(-1);
            const auto positive = section.id_to_lane.find(1);
            if ((road.junction.empty() || road.junction == "-1") &&
                negative != section.id_to_lane.end() &&
                positive != section.id_to_lane.end())
            {
                const std::uint64_t negative_id = builder.PhysicalLaneId(negative->second.key);
                const std::uint64_t positive_id = builder.PhysicalLaneId(positive->second.key);
                assert(ContainsId(lanes.at(negative_id)->classification().left_adjacent_lane_id(), positive_id));
                assert(ContainsId(lanes.at(positive_id)->classification().right_adjacent_lane_id(), negative_id));
            }
        }
    }
}

bool HasOpenDriveSignalReference(const osi3::TrafficSign& sign,
                                 const std::string& road_id,
                                 const std::string& signal_id)
{
    for (const osi3::ExternalReference& reference : sign.source_reference())
    {
        if (reference.type() == "net.asam.opendrive" &&
            reference.identifier_size() == 2 &&
            reference.identifier(0) == road_id &&
            reference.identifier(1) == signal_id)
            return true;
    }
    return false;
}

void CheckDefaultSignalValidityFixture(const odr::OpenDriveMap& map,
                                       const odr::osi::OsiGroundTruthBuilder& builder,
                                       const osi3::GroundTruth& ground_truth)
{
    const pugi::xml_node header = map.xml_doc.child("OpenDRIVE").child("header");
    if (std::string(header.attribute("name").as_string()) != "osi-signal-default-validity")
        return;

    const odr::Road& road = map.id_to_road.at("3");
    const odr::RoadSignal& signal = road.id_to_signal.at("7");
    assert(!road.left_hand_traffic);
    assert(signal.orientation == "+");
    assert(signal.zOffset == 0.0);
    assert(signal.height > 0.0 && signal.width > 0.0);
    assert(signal.lane_validities.empty());

    const double section_s = road.get_lanesection_s0(signal.s0);
    const odr::LaneSection& section = road.s_to_lanesection.at(section_s);
    const odr::Lane& negative_lane = section.id_to_lane.at(-1);
    const odr::Lane& positive_lane = section.id_to_lane.at(1);
    const std::uint64_t expected_physical = builder.PhysicalLaneId(negative_lane.key);
    const std::uint64_t unexpected_physical = builder.PhysicalLaneId(positive_lane.key);
    const std::uint64_t expected_logical = builder.LogicalLaneId(negative_lane.key);
    const std::uint64_t unexpected_logical = builder.LogicalLaneId(positive_lane.key);

    const osi3::TrafficSign* output = nullptr;
    for (const osi3::TrafficSign& candidate : ground_truth.traffic_sign())
    {
        if (!HasOpenDriveSignalReference(candidate, road.id, signal.id))
            continue;
        assert(output == nullptr);
        output = &candidate;
    }
    assert(output != nullptr);

    const osi3::TrafficSign::MainSign::Classification& classification =
        output->main_sign().classification();
    assert(classification.assigned_lane_id_size() == 1);
    assert(classification.assigned_lane_id(0).value() == expected_physical);
    assert(classification.assigned_lane_id(0).value() != unexpected_physical);
    assert(classification.logical_lane_assignment_size() == 1);
    assert(classification.logical_lane_assignment(0).assigned_lane_id().value() == expected_logical);
    assert(classification.logical_lane_assignment(0).assigned_lane_id().value() != unexpected_logical);
}

void CheckZeroWidthConnectionFixture(const odr::OpenDriveMap& map,
                                     const odr::osi::OsiGroundTruthBuilder& builder,
                                     const osi3::GroundTruth& ground_truth)
{
    const pugi::xml_node header = map.xml_doc.child("OpenDRIVE").child("header");
    if (std::string(header.attribute("name").as_string()) !=
        "osi-zero-width-connection")
        return;

    const odr::Road& road = map.id_to_road.at("taper");
    const odr::Lane& first =
        road.s_to_lanesection.at(0.0).id_to_lane.at(-1);
    const odr::Lane& second =
        road.s_to_lanesection.at(10.0).id_to_lane.at(-1);
    std::map<std::uint64_t, const osi3::LogicalLane*> logical_lanes;
    std::map<std::uint64_t, const osi3::LogicalLaneBoundary*> logical_boundaries;
    std::map<std::uint64_t, const osi3::LaneBoundary*> physical_boundaries;
    for (const osi3::LogicalLane& lane : ground_truth.logical_lane())
        logical_lanes.emplace(lane.id().value(), &lane);
    for (const osi3::LogicalLaneBoundary& boundary :
         ground_truth.logical_lane_boundary())
        logical_boundaries.emplace(boundary.id().value(), &boundary);
    for (const osi3::LaneBoundary& boundary : ground_truth.lane_boundary())
        physical_boundaries.emplace(boundary.id().value(), &boundary);

    const osi3::LogicalLane& first_output =
        *logical_lanes.at(builder.LogicalLaneId(first.key));
    const osi3::LogicalLane& second_output =
        *logical_lanes.at(builder.LogicalLaneId(second.key));
    assert(first_output.successor_lane_size() == 0);
    assert(second_output.predecessor_lane_size() == 0);

    // A composite high-level roadMark without detailed <type><line> records
    // still represents two physical markings, not one text-valued marking.
    assert(first_output.right_boundary_id_size() == 1);
    const osi3::LogicalLaneBoundary& outer =
        *logical_boundaries.at(first_output.right_boundary_id(0).value());
    assert(outer.physical_boundary_id_size() == 2);
    std::set<int> marking_types;
    for (const osi3::Identifier& id : outer.physical_boundary_id())
        marking_types.insert(
            physical_boundaries.at(id.value())->classification().type());
    assert(marking_types.count(osi3::LaneBoundary::Classification::TYPE_SOLID_LINE));
    assert(marking_types.count(osi3::LaneBoundary::Classification::TYPE_DASHED_LINE));
}

void CheckCrossSectionMarkingFixture(
    const odr::OpenDriveMap& map,
    const odr::osi::OsiGroundTruthBuilder& builder,
    const osi3::GroundTruth& ground_truth)
{
    const pugi::xml_node header = map.xml_doc.child("OpenDRIVE").child("header");
    if (std::string(header.attribute("name").as_string()) !=
        "osi-cross-section-marking")
        return;

    std::map<std::uint64_t, const osi3::LogicalLaneBoundary*> logical_boundaries;
    std::map<std::uint64_t, const osi3::LaneBoundary*> physical_boundaries;
    for (const osi3::LogicalLaneBoundary& boundary :
         ground_truth.logical_lane_boundary())
        logical_boundaries.emplace(boundary.id().value(), &boundary);
    for (const osi3::LaneBoundary& boundary : ground_truth.lane_boundary())
        physical_boundaries.emplace(boundary.id().value(), &boundary);

    const auto logical = std::find_if(
        ground_truth.logical_lane().begin(), ground_truth.logical_lane().end(),
        [&builder](const osi3::LogicalLane& lane) {
            return lane.id().value() == builder.LogicalLaneId(
                odr::LaneKey("markings", 10.0, -1));
        });
    assert(logical != ground_truth.logical_lane().end());
    assert(logical->right_boundary_id_size() == 2);

    bool found_no_line_prefix = false;
    bool found_solid_suffix = false;
    for (const osi3::Identifier& id : logical->right_boundary_id())
    {
        const osi3::LogicalLaneBoundary& logical_boundary =
            *logical_boundaries.at(id.value());
        assert(logical_boundary.physical_boundary_id_size() == 1);
        const osi3::LaneBoundary& physical =
            *physical_boundaries.at(
                logical_boundary.physical_boundary_id(0).value());
        assert(physical.boundary_line_size() >= 2);
        assert(logical_boundary.boundary_line_size() >= 2);
        const double start_s = logical_boundary.boundary_line(0).s_position();
        const double end_s = logical_boundary.boundary_line(
            logical_boundary.boundary_line_size() - 1).s_position();
        if (physical.classification().type() ==
            osi3::LaneBoundary::Classification::TYPE_NO_LINE)
            found_no_line_prefix = found_no_line_prefix ||
                (std::abs(start_s - 10.0) < 1e-9 &&
                 std::abs(end_s - 15.0) < 1e-9);
        if (physical.classification().type() ==
            osi3::LaneBoundary::Classification::TYPE_SOLID_LINE)
            found_solid_suffix = found_solid_suffix ||
                (std::abs(start_s - 15.0) < 1e-9 &&
                 std::abs(end_s - 20.0) < 1e-9);
    }
    assert(found_no_line_prefix);
    assert(found_solid_suffix);
}

} // namespace

int main(int argc, char** argv)
{
    assert(argc == 2);
    odr::OpenDriveMap map(argv[1]);
    odr::osi::GroundTruthBuildOptions options;
    options.include_static_traffic_signs = true;
    odr::osi::OsiGroundTruthBuilder builder(map, options);

    odr::osi::HostVehicleState host;
    host.id = 42;
    host.timestamp.seconds = 12;
    host.timestamp.nanos = 345;
    host.geometry.dimension = {4.5, 1.8, 1.5};
    host.geometry.bbcenter_to_rear = {-1.2, 0.0, -0.4};
    host.geometry.bbcenter_to_front = {1.4, 0.0, -0.4};
    host.geometry.ground_clearance = 0.15;
    host.geometry.number_wheels = 4;
    host.geometry.vehicle_type = osi3::MovingObject::VehicleClassification::TYPE_CAR;
    host.geometry.vehicle_role = osi3::MovingObject::VehicleClassification::ROLE_CIVIL;
    host.ground_truth.position = {100.0, 200.0, 1.0};
    host.ground_truth.velocity = {3.0, 0.0, 0.0};
    host.onboard_localization.position = {true, {100.2, 199.9, 1.0}};
    host.onboard_motion.current_curvature = {true, 0.01};

    const osi3::LogicalLane& route_lane = builder.static_map_ground_truth().logical_lane(0);
    host.planned_route.is_set = true;
    host.planned_route.value.mutable_route_id()->set_value(7);
    osi3::Route::LogicalLaneSegment* route_lane_segment =
        host.planned_route.value.add_route_segment()->add_lane_segment();
    route_lane_segment->mutable_logical_lane_id()->CopyFrom(route_lane.id());
    route_lane_segment->set_start_s(route_lane.start_s());
    route_lane_segment->set_end_s(route_lane.end_s());

    odr::osi::GroundTruthFrame frame;
    frame.host_vehicle = host;
    const osi3::GroundTruth ground_truth = builder.BuildGroundTruth(frame);
    const osi3::HostVehicleData host_vehicle_data = builder.BuildHostVehicleData(host);

    odr::OpenDriveMap centered_map(argv[1], true);
    odr::osi::OsiGroundTruthBuilder centered_builder(centered_map, options);
    const osi3::GroundTruth& centered_static = centered_builder.static_map_ground_truth();
    if (centered_map.x_offs != 0.0 || centered_map.y_offs != 0.0)
    {
        assert(centered_static.has_proj_frame_offset());
        assert(centered_static.proj_frame_offset().position().x() == centered_map.x_offs);
        assert(centered_static.proj_frame_offset().position().y() == centered_map.y_offs);
        assert(centered_static.proj_frame_offset().position().z() == 0.0);
        assert(centered_static.proj_frame_offset().yaw() == 0.0);
    }

    assert(ground_truth.version().version_major() == 3);
    assert(ground_truth.version().version_minor() == 7);
    assert(ground_truth.version().version_patch() == 0);
    assert(ground_truth.timestamp().seconds() == 12);
    assert(ground_truth.timestamp().nanos() == 345);
    assert(ground_truth.lane_size() > 1);
    assert(ground_truth.logical_lane_size() > 0);
    assert(ground_truth.reference_line_size() > 0);
    CheckMapReferences(ground_truth);
    CheckDrivingSideAndCenterAdjacency(map, builder, ground_truth);
    CheckDefaultSignalValidityFixture(map, builder, ground_truth);
    CheckZeroWidthConnectionFixture(map, builder, ground_truth);
    CheckCrossSectionMarkingFixture(map, builder, ground_truth);

    assert(host_vehicle_data.host_vehicle_id().value() == ground_truth.host_vehicle_id().value());
    assert(host_vehicle_data.vehicle_localization().position().x() == 100.2);
    assert(host_vehicle_data.vehicle_localization().position().x() != ground_truth.moving_object(0).base().position().x());
    assert(host_vehicle_data.vehicle_motion().has_current_curvature());
    assert(!host_vehicle_data.vehicle_motion().has_position());
    assert(host_vehicle_data.has_route());
    assert(host_vehicle_data.route().route_id().value() == 7);
    assert(host_vehicle_data.route().route_segment(0).lane_segment(0).logical_lane_id().value() == route_lane.id().value());

    std::map<std::uint64_t, const osi3::LogicalLane*> logical_lanes;
    for (const osi3::LogicalLane& lane :
         builder.static_map_ground_truth().logical_lane())
        logical_lanes.emplace(lane.id().value(), &lane);
    bool exercised_relation_interval = false;
    bool has_adjacent_relation = false;
    for (const osi3::LogicalLane& source :
         builder.static_map_ground_truth().logical_lane())
    {
        has_adjacent_relation = has_adjacent_relation ||
            source.left_adjacent_lane_size() > 0 ||
            source.right_adjacent_lane_size() > 0;
        auto exercise_relation = [&](const osi3::LogicalLane::LaneRelation& relation) {
            if (!relation.has_other_lane_id() ||
                !relation.other_lane_id().has_value())
                return false;
            const auto target = logical_lanes.find(
                relation.other_lane_id().value());
            if (target == logical_lanes.end() ||
                target->second->id().value() == source.id().value())
                return false;
            const double source_begin = relation.has_start_s()
                                            ? relation.start_s()
                                            : source.start_s();
            const double source_end = relation.has_end_s()
                                          ? relation.end_s()
                                          : source.end_s();
            const double target_begin = relation.has_start_s_other()
                                            ? relation.start_s_other()
                                            : target->second->start_s();
            const double target_end = relation.has_end_s_other()
                                          ? relation.end_s_other()
                                          : target->second->end_s();
            if (std::abs(source_end - source_begin) <= 1e-3 ||
                std::abs(target_end - target_begin) <= 1e-3)
                return false;
            const auto interpolate = [](const double begin,
                                        const double end,
                                        const double ratio) {
                return begin + ratio * (end - begin);
            };

            odr::osi::HostVehicleState aligned = host;
            aligned.planned_route.value.Clear();
            aligned.planned_route.value.mutable_route_id()->set_value(8);
            osi3::Route::RouteSegment* aligned_segment =
                aligned.planned_route.value.add_route_segment();
            osi3::Route::LogicalLaneSegment* source_segment =
                aligned_segment->add_lane_segment();
            source_segment->mutable_logical_lane_id()->CopyFrom(source.id());
            source_segment->set_start_s(
                interpolate(source_begin, source_end, 0.1));
            source_segment->set_end_s(
                interpolate(source_begin, source_end, 0.2));
            osi3::Route::LogicalLaneSegment* target_segment =
                aligned_segment->add_lane_segment();
            target_segment->mutable_logical_lane_id()->CopyFrom(
                target->second->id());
            target_segment->set_start_s(
                interpolate(target_begin, target_end, 0.1));
            target_segment->set_end_s(
                interpolate(target_begin, target_end, 0.2));
            (void)builder.BuildHostVehicleData(aligned);

            odr::osi::HostVehicleState misaligned = aligned;
            osi3::Route::LogicalLaneSegment* misaligned_target =
                misaligned.planned_route.value.mutable_route_segment(0)
                    ->mutable_lane_segment(1);
            misaligned_target->set_start_s(
                interpolate(target_begin, target_end, 0.8));
            misaligned_target->set_end_s(
                interpolate(target_begin, target_end, 0.9));
            bool rejected = false;
            try
            {
                (void)builder.BuildHostVehicleData(misaligned);
            }
            catch (const std::invalid_argument&)
            {
                rejected = true;
            }
            assert(rejected);
            return true;
        };

        for (const osi3::LogicalLane::LaneRelation& relation :
             source.left_adjacent_lane())
            if (exercise_relation(relation))
            {
                exercised_relation_interval = true;
                break;
            }
        if (!exercised_relation_interval)
            for (const osi3::LogicalLane::LaneRelation& relation :
                 source.right_adjacent_lane())
                if (exercise_relation(relation))
                {
                    exercised_relation_interval = true;
                    break;
                }
        if (exercised_relation_interval)
            break;
    }
    assert(exercised_relation_interval || !has_adjacent_relation);

    bool rejected_invalid_runtime_id = false;
    try
    {
        odr::osi::GroundTruthFrame invalid = frame;
        osi3::MovingObject object = builder.PopulateHostMovingObject(host);
        object.mutable_id()->set_value(UINT64_MAX);
        invalid.other_moving_objects.push_back(object);
        (void)builder.BuildGroundTruth(invalid);
    }
    catch (const std::invalid_argument&)
    {
        rejected_invalid_runtime_id = true;
    }
    assert(rejected_invalid_runtime_id);

    bool rejected_unknown_runtime_type = false;
    try
    {
        odr::osi::GroundTruthFrame invalid = frame;
        osi3::MovingObject object = builder.PopulateHostMovingObject(host);
        object.mutable_id()->set_value(43);
        object.set_type(osi3::MovingObject::TYPE_UNKNOWN);
        invalid.other_moving_objects.push_back(object);
        (void)builder.BuildGroundTruth(invalid);
    }
    catch (const std::invalid_argument&)
    {
        rejected_unknown_runtime_type = true;
    }
    assert(rejected_unknown_runtime_type);

    bool rejected_nonfinite_runtime_value = false;
    try
    {
        odr::osi::GroundTruthFrame invalid = frame;
        osi3::MovingObject object = builder.PopulateHostMovingObject(host);
        object.mutable_id()->set_value(44);
        object.mutable_base()->mutable_position()->set_x(std::numeric_limits<double>::quiet_NaN());
        invalid.other_moving_objects.push_back(object);
        (void)builder.BuildGroundTruth(invalid);
    }
    catch (const std::invalid_argument&)
    {
        rejected_nonfinite_runtime_value = true;
    }
    assert(rejected_nonfinite_runtime_value);

    bool rejected_bad_timestamp = false;
    try
    {
        host.timestamp.nanos = 1000000000U;
        (void)builder.BuildHostVehicleData(host);
    }
    catch (const std::invalid_argument&)
    {
        rejected_bad_timestamp = true;
    }
    assert(rejected_bad_timestamp);

    bool rejected_bad_route_reference = false;
    try
    {
        odr::osi::HostVehicleState invalid_host = host;
        invalid_host.timestamp.nanos = 345;
        invalid_host.planned_route.value.mutable_route_segment(0)->mutable_lane_segment(0)->mutable_logical_lane_id()->set_value(123);
        (void)builder.BuildHostVehicleData(invalid_host);
    }
    catch (const std::invalid_argument&)
    {
        rejected_bad_route_reference = true;
    }
    assert(rejected_bad_route_reference);

    bool rejected_disconnected_route = false;
    try
    {
        odr::osi::HostVehicleState invalid_host = host;
        invalid_host.timestamp.nanos = 345;
        osi3::Route::LogicalLaneSegment* disconnected =
            invalid_host.planned_route.value.add_route_segment()->add_lane_segment();
        disconnected->mutable_logical_lane_id()->CopyFrom(route_lane.id());
        disconnected->set_start_s(route_lane.start_s());
        disconnected->set_end_s(route_lane.end_s());
        (void)builder.BuildHostVehicleData(invalid_host);
    }
    catch (const std::invalid_argument&)
    {
        rejected_disconnected_route = true;
    }
    assert(rejected_disconnected_route);

    bool rejected_zero_length_route_lane = false;
    try
    {
        odr::osi::HostVehicleState invalid_host = host;
        invalid_host.timestamp.nanos = 345;
        osi3::Route::LogicalLaneSegment* lane_segment =
            invalid_host.planned_route.value.mutable_route_segment(0)->mutable_lane_segment(0);
        lane_segment->set_end_s(lane_segment->start_s());
        (void)builder.BuildHostVehicleData(invalid_host);
    }
    catch (const std::invalid_argument&)
    {
        rejected_zero_length_route_lane = true;
    }
    assert(rejected_zero_length_route_lane);

    bool exercised_connected_route = false;
    for (const osi3::LogicalLane& source :
         builder.static_map_ground_truth().logical_lane())
    {
        if (source.successor_lane_size() == 0)
            continue;
        const osi3::LogicalLane::LaneConnection& connection =
            source.successor_lane(0);
        const auto target = logical_lanes.find(connection.other_lane_id().value());
        if (target == logical_lanes.end() ||
            !connection.has_at_begin_of_other_lane())
            continue;
        odr::osi::HostVehicleState connected = host;
        connected.timestamp.nanos = 345;
        connected.planned_route.value.Clear();
        connected.planned_route.value.mutable_route_id()->set_value(9);
        osi3::Route::LogicalLaneSegment* first =
            connected.planned_route.value.add_route_segment()->add_lane_segment();
        first->mutable_logical_lane_id()->CopyFrom(source.id());
        first->set_start_s(source.start_s());
        first->set_end_s(source.end_s());
        osi3::Route::LogicalLaneSegment* second =
            connected.planned_route.value.add_route_segment()->add_lane_segment();
        second->mutable_logical_lane_id()->CopyFrom(target->second->id());
        second->set_start_s(connection.at_begin_of_other_lane()
                                ? target->second->start_s()
                                : target->second->end_s());
        second->set_end_s(connection.at_begin_of_other_lane()
                              ? target->second->end_s()
                              : target->second->start_s());
        (void)builder.BuildHostVehicleData(connected);
        exercised_connected_route = true;
        break;
    }
    // Some focused fixtures contain a single isolated LogicalLane. The real
    // map cases must exercise a true cross-RouteSegment connection.
    assert(exercised_connected_route ||
           builder.static_map_ground_truth().logical_lane_size() <= 2);

    odr::osi::HostVehicleState reversed_route = host;
    reversed_route.timestamp.nanos = 345;
    osi3::Route::LogicalLaneSegment* reversed =
        reversed_route.planned_route.value.mutable_route_segment(0)->mutable_lane_segment(0);
    reversed->set_start_s(route_lane.end_s());
    reversed->set_end_s(route_lane.start_s());
    (void)builder.BuildHostVehicleData(reversed_route);

    bool rejected_out_of_range_route = false;
    try
    {
        odr::osi::HostVehicleState invalid = host;
        invalid.timestamp.nanos = 345;
        invalid.planned_route.value.mutable_route_segment(0)->mutable_lane_segment(0)->set_start_s(
            route_lane.start_s() - 1.0);
        (void)builder.BuildHostVehicleData(invalid);
    }
    catch (const std::invalid_argument&)
    {
        rejected_out_of_range_route = true;
    }
    assert(rejected_out_of_range_route);

    auto rejects_ground_truth = [&builder](const odr::osi::GroundTruthFrame& value) {
        try
        {
            (void)builder.BuildGroundTruth(value);
            return false;
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }
    };

    odr::osi::GroundTruthFrame dangling_sign_frame = frame;
    osi3::TrafficSign dangling_sign;
    dangling_sign.mutable_id()->set_value(50);
    osi3::Dimension3d* sign_dimension = dangling_sign.mutable_main_sign()->mutable_base()->mutable_dimension();
    sign_dimension->set_length(0.2);
    sign_dimension->set_width(0.8);
    sign_dimension->set_height(0.8);
    osi3::TrafficSign::MainSign::Classification* sign_classification =
        dangling_sign.mutable_main_sign()->mutable_classification();
    sign_classification->set_type(osi3::TrafficSign::MainSign::Classification::TYPE_OTHER);
    sign_classification->set_variability(osi3::TrafficSign::VARIABILITY_FIXED);
    sign_classification->add_assigned_lane_id()->set_value(123);
    dangling_sign_frame.runtime_traffic_signs.push_back(dangling_sign);
    assert(rejects_ground_truth(dangling_sign_frame));

    odr::osi::GroundTruthFrame dangling_arrow_frame = frame;
    osi3::TrafficSign dangling_arrow_sign = dangling_sign;
    dangling_arrow_sign.mutable_main_sign()->mutable_classification()->clear_assigned_lane_id();
    osi3::TrafficSign::SupplementarySign::Classification::Arrow* arrow =
        dangling_arrow_sign.add_supplementary_sign()->mutable_classification()->add_arrow();
    arrow->add_direction(osi3::TrafficSign::SupplementarySign::Classification::Arrow::DIRECTION_DIRECT_0_DEG);
    arrow->add_lane_id()->set_value(123);
    dangling_arrow_frame.runtime_traffic_signs.push_back(dangling_arrow_sign);
    assert(rejects_ground_truth(dangling_arrow_frame));

    odr::osi::GroundTruthFrame valid_arrow_frame = frame;
    osi3::TrafficSign valid_arrow_sign = dangling_arrow_sign;
    valid_arrow_sign.mutable_main_sign()->mutable_classification()
        ->add_logical_lane_assignment()->mutable_assigned_lane_id()->CopyFrom(
            route_lane.id());
    valid_arrow_sign.mutable_supplementary_sign(0)->mutable_classification()
        ->mutable_arrow(0)->mutable_lane_id(0)->CopyFrom(
            builder.static_map_ground_truth().lane(0).id());
    valid_arrow_frame.runtime_traffic_signs.push_back(valid_arrow_sign);
    (void)builder.BuildGroundTruth(valid_arrow_frame);

    odr::osi::GroundTruthFrame wrong_arrow_type_frame = frame;
    osi3::TrafficSign wrong_arrow_type = valid_arrow_sign;
    wrong_arrow_type.mutable_supplementary_sign(0)->mutable_classification()
        ->mutable_arrow(0)->mutable_lane_id(0)->CopyFrom(route_lane.id());
    wrong_arrow_type_frame.runtime_traffic_signs.push_back(wrong_arrow_type);
    assert(rejects_ground_truth(wrong_arrow_type_frame));

    odr::osi::GroundTruthFrame dangling_light_frame = frame;
    osi3::TrafficLight dangling_light;
    dangling_light.mutable_id()->set_value(51);
    osi3::Dimension3d* light_dimension = dangling_light.mutable_base()->mutable_dimension();
    light_dimension->set_length(0.2);
    light_dimension->set_width(0.2);
    light_dimension->set_height(0.2);
    osi3::TrafficLight::Classification* light_classification = dangling_light.mutable_classification();
    light_classification->set_color(osi3::TrafficLight::Classification::COLOR_RED);
    light_classification->set_icon(osi3::TrafficLight::Classification::ICON_NONE);
    light_classification->set_mode(osi3::TrafficLight::Classification::MODE_CONSTANT);
    light_classification->add_logical_lane_assignment()->mutable_assigned_lane_id()->set_value(123);
    dangling_light_frame.runtime_traffic_lights.push_back(dangling_light);
    assert(rejects_ground_truth(dangling_light_frame));

    odr::osi::GroundTruthFrame valid_light_frame = frame;
    osi3::TrafficLight valid_light = dangling_light;
    valid_light.mutable_classification()->clear_logical_lane_assignment();
    valid_light.mutable_classification()->add_assigned_lane_id()->CopyFrom(
        builder.static_map_ground_truth().lane(0).id());
    valid_light.mutable_classification()->add_logical_lane_assignment()
        ->mutable_assigned_lane_id()->CopyFrom(route_lane.id());
    valid_light_frame.runtime_traffic_lights.push_back(valid_light);
    (void)builder.BuildGroundTruth(valid_light_frame);

    odr::osi::GroundTruthFrame wrong_light_type_frame = frame;
    osi3::TrafficLight wrong_light_type = valid_light;
    wrong_light_type.mutable_classification()->mutable_logical_lane_assignment(0)
        ->mutable_assigned_lane_id()->CopyFrom(
            builder.static_map_ground_truth().lane(0).id());
    wrong_light_type_frame.runtime_traffic_lights.push_back(wrong_light_type);
    assert(rejects_ground_truth(wrong_light_type_frame));

    odr::osi::GroundTruthFrame dangling_marking_frame = frame;
    osi3::RoadMarking dangling_marking;
    dangling_marking.mutable_id()->set_value(52);
    osi3::Dimension3d* marking_dimension = dangling_marking.mutable_base()->mutable_dimension();
    marking_dimension->set_length(1.0);
    marking_dimension->set_width(1.0);
    marking_dimension->set_height(0.01);
    dangling_marking.mutable_classification()->set_type(osi3::RoadMarking::Classification::TYPE_OTHER);
    dangling_marking.mutable_classification()->add_assigned_lane_id()->set_value(123);
    dangling_marking_frame.runtime_road_markings.push_back(dangling_marking);
    assert(rejects_ground_truth(dangling_marking_frame));

    bool rejected_zero_length_lane_section = false;
    odr::Road& semantic_road = map.id_to_road.begin()->second;
    odr::LaneSection zero_length = semantic_road.s_to_lanesection.rbegin()->second;
    zero_length.s0 = semantic_road.length;
    const auto inserted_zero =
        semantic_road.s_to_lanesection.emplace(semantic_road.length, zero_length);
    assert(inserted_zero.second);
    try
    {
        odr::osi::OsiGroundTruthBuilder invalid_builder(map, options);
        (void)invalid_builder;
    }
    catch (const std::invalid_argument&)
    {
        rejected_zero_length_lane_section = true;
    }
    semantic_road.s_to_lanesection.erase(inserted_zero.first);
    assert(rejected_zero_length_lane_section);

    bool rejected_nonfinite_signal = false;
    odr::Road* road_with_signal = nullptr;
    for (auto& id_road : map.id_to_road)
    {
        if (!id_road.second.id_to_signal.empty())
        {
            road_with_signal = &id_road.second;
            break;
        }
    }
    if (road_with_signal)
    {
        odr::RoadSignal& invalid_signal =
            road_with_signal->id_to_signal.begin()->second;
        const double original_t = invalid_signal.t0;
        invalid_signal.t0 = std::numeric_limits<double>::quiet_NaN();
        try
        {
            odr::osi::OsiGroundTruthBuilder invalid_builder(map, options);
            (void)invalid_builder;
        }
        catch (const std::invalid_argument&)
        {
            rejected_nonfinite_signal = true;
        }
        invalid_signal.t0 = original_t;
        assert(rejected_nonfinite_signal);
    }

    std::cout << argv[1] << ": lanes=" << ground_truth.lane_size() << ", boundaries=" << ground_truth.lane_boundary_size()
              << ", logical_lanes=" << ground_truth.logical_lane_size() << ", signs=" << ground_truth.traffic_sign_size() << '\n';
    return 0;
}
