#pragma once

#include "OpenDriveMap.h"

#include "osi_groundtruth.pb.h"
#include "osi_hostvehicledata.pb.h"
#include "osi_route.pb.h"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace odr
{
namespace osi
{

// OSI identifiers emitted from OpenDRIVE use the upper half of uint64_t.
// Runtime/simulator identifiers must stay in the lower half. This makes the
// global OSI identifier rule enforceable without relying on source IDs being
// numeric (OpenDRIVE road, lane and signal IDs are strings/scoped values).
constexpr std::uint64_t kStaticIdNamespaceBegin = UINT64_C(1) << 63;
constexpr std::uint64_t kDynamicIdNamespaceEnd = kStaticIdNamespaceBegin - 1;

struct Timestamp
{
    std::int64_t  seconds = 0;
    std::uint32_t nanos = 0;
};

struct Vector3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Orientation3
{
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

struct HostVehicleGeometry
{
    // Bounding-box dimensions in metres. All three values must be positive.
    Vector3 dimension;
    Vector3 bbcenter_to_rear;
    Vector3 bbcenter_to_front;
    double  ground_clearance = 0.0;
    std::uint32_t number_wheels = 0;

    osi3::MovingObject::VehicleClassification::Type vehicle_type =
        osi3::MovingObject::VehicleClassification::TYPE_UNKNOWN;
    osi3::MovingObject::VehicleClassification::Role vehicle_role =
        osi3::MovingObject::VehicleClassification::ROLE_UNKNOWN;
};

struct GroundTruthVehicleState
{
    // Ground-truth BaseMoving uses the centre of the bounding box.
    Vector3      position;
    Orientation3 orientation;
    Vector3      velocity;
    Vector3      acceleration;
    Orientation3 orientation_rate;
    Orientation3 orientation_acceleration;
};

template<typename T>
struct OptionalValue
{
    bool is_set = false;
    T    value{};
};

struct OnboardLocalizationState
{
    // HVD localization also uses the centre of the bounding box. These values
    // are the vehicle's estimate and are deliberately not copied from truth.
    OptionalValue<Vector3>      position;
    OptionalValue<Orientation3> orientation;
    OptionalValue<Vector3>      geodetic_longitude_latitude_altitude;
};

struct OnboardMotionState
{
    // HVD VehicleMotion uses the middle of the rear axle, not the bounding-box
    // centre. Every field is optional and is serialized only when supplied.
    OptionalValue<Vector3>      position;
    OptionalValue<Orientation3> orientation;
    OptionalValue<Vector3>      velocity;
    OptionalValue<Orientation3> orientation_rate;
    OptionalValue<Vector3>      acceleration;
    OptionalValue<double>       current_curvature;
};

struct HostVehicleState
{
    // Dynamic IDs are caller-owned and must be in [0, kDynamicIdNamespaceEnd].
    std::uint64_t id = 0;
    Timestamp     timestamp;

    HostVehicleGeometry    geometry;
    GroundTruthVehicleState ground_truth;
    OnboardLocalizationState onboard_localization;
    OnboardMotionState       onboard_motion;

    // The caller-owned navigation result. It is copied into HVD only when
    // explicitly supplied; the builder never derives a planned route from the
    // GroundTruth road network. route_id is participant-local and therefore is
    // not part of the static/dynamic GroundTruth identifier namespaces. Every
    // logical_lane_id, however, must refer to this builder's static map.
    OptionalValue<osi3::Route> planned_route;

    OptionalValue<double> curb_weight;
    OptionalValue<osi3::HostVehicleData::VehicleBasics::OperatingState> operating_state;
    OptionalValue<double> acceleration_pedal;
    OptionalValue<double> clutch_pedal;
    OptionalValue<std::int32_t> transmission_gear;
    OptionalValue<double> brake_pedal;
    OptionalValue<double> steering_wheel_angle;
    OptionalValue<double> steering_wheel_angular_speed;
    OptionalValue<double> steering_wheel_torque;
};

struct GroundTruthFrame
{
    HostVehicleState host_vehicle;

    // These are explicit simulator-owned runtime states. The builder validates
    // IDs globally and never invents traffic-light bulb states.
    std::vector<osi3::MovingObject>    other_moving_objects;
    std::vector<osi3::StationaryObject> runtime_stationary_objects;
    std::vector<osi3::TrafficSign>      runtime_traffic_signs;
    std::vector<osi3::TrafficLight>     runtime_traffic_lights;
    std::vector<osi3::RoadMarking>      runtime_road_markings;
};

struct GroundTruthBuildOptions
{
    // Must be <= 0.05 m for the OSI XY approximation requirement. A stricter
    // default also leaves room for floating-point and conversion error.
    double geometry_tolerance = 0.02;

    // Empty means OpenDriveMap::xodr_file.
    std::string map_reference;

    // Static OpenDRIVE signals are emitted only as TrafficSign. Dynamic XODR
    // signals are not TrafficLight bulb states and are intentionally skipped.
    bool   include_static_traffic_signs = true;
    double traffic_sign_depth = 0.20;
};

class OsiGroundTruthBuilder
{
public:
    explicit OsiGroundTruthBuilder(const OpenDriveMap& map, GroundTruthBuildOptions options = {});

    // Generates a complete frame header, adds the host MovingObject from the
    // same HostVehicleState used by BuildHostVehicleData(), and appends explicit
    // simulator-owned runtime objects.
    osi3::GroundTruth BuildGroundTruth(const GroundTruthFrame& frame) const;

    // HVD contains only fields explicitly supplied in HostVehicleState. Truth
    // values are never reused as onboard estimates.
    osi3::HostVehicleData BuildHostVehicleData(const HostVehicleState& state) const;

    osi3::MovingObject PopulateHostMovingObject(const HostVehicleState& state) const;

    // Stable IDs are useful for assigning runtime objects to map lanes.
    std::uint64_t PhysicalLaneId(const LaneKey& key) const;
    std::uint64_t LogicalLaneId(const LaneKey& key) const;

    const osi3::GroundTruth& static_map_ground_truth() const { return static_ground_truth_; }

private:
    osi3::GroundTruth static_ground_truth_;
    std::vector<std::pair<std::string, std::uint64_t>> stable_ids_;
};

} // namespace osi
} // namespace odr
