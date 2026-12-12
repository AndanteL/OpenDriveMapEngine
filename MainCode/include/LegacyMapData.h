#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

// Byte-for-byte definitions used by the historical 0x678 payload. The legacy
// misspelling Ponit_3D is intentionally retained for source and ABI
// compatibility; Point3D is provided for new code.
#pragma pack(push, 1)

struct Ponit_3D
{
    int roadid;
    double x;
    double y;
    double z;
    double s;
    double t;
};
using Point3D = Ponit_3D;

struct Gnss
{
    double x;
    double y;
    double z;
};

struct Width
{
    double sOffset;
    double a;
    double b;
    double c;
    double d;
};

struct TrafficLight
{
    Gnss gnss_position;
    int lane_id_tfc_light[10];
    int traffic_light_id;
};

struct TrafficSign
{
    int sign_type;
    Gnss gnss_position;
    double sign_value;
    char sign_unit[32];
    int lane_id_tfc_sign[10];
    int traffic_sign_id;
};

struct TrafficObj
{
    int groundmarking_id;
    Gnss points;
    int gdm_type;
    double sign_value;
    char sign_unit[32];
    int lane_id_groundmarking[10];
};

struct Link
{
    int elementId;
};

struct RoadMark
{
    int id;
    double width;
    double height;
    char type[32];
    char color[32];
};

struct Lane
{
    int id;
    double speed;
    char type[32];
    Link predecessor[10];
    Link successor[10];
    RoadMark roadMark;
    double width[10];
};

struct ST_YAW
{
    double s;
    double yaw;
    double x;
    double y;
};

struct RoadInfo
{
    int id;
    char type[32];
    double length;
    Lane lane[20];
    int st_yaw_index;
    ST_YAW st_yaw[300];
    // Qualified type names: GCC rejects a member whose name hides the type it
    // is declared with ("changes meaning of ..."), and the historical member
    // names are part of the V1 source/ABI contract.
    ::TrafficLight TrafficLight[20];
    ::TrafficSign TrafficSign[20];
    ::TrafficObj TrafficObj[40];
};

#pragma pack(pop)

static_assert(sizeof(int) == 4, "legacy map ABI requires 32-bit int");
static_assert(sizeof(double) == 8, "legacy map ABI requires 64-bit double");
static_assert(sizeof(Ponit_3D) == 44, "legacy Ponit_3D ABI changed");
static_assert(sizeof(Gnss) == 24, "legacy Gnss ABI changed");
static_assert(sizeof(Width) == 40, "legacy Width ABI changed");
static_assert(sizeof(TrafficLight) == 68, "legacy TrafficLight ABI changed");
static_assert(sizeof(TrafficSign) == 112, "legacy TrafficSign ABI changed");
static_assert(sizeof(TrafficObj) == 112, "legacy TrafficObj ABI changed");
static_assert(sizeof(RoadMark) == 84, "legacy RoadMark ABI changed");
static_assert(sizeof(Lane) == 288, "legacy Lane ABI changed");
static_assert(sizeof(ST_YAW) == 32, "legacy ST_YAW ABI changed");
static_assert(sizeof(RoadInfo) == 23488, "legacy RoadInfo ABI changed");
static_assert(alignof(Ponit_3D) == 1 && alignof(Lane) == 1 && alignof(RoadInfo) == 1,
              "legacy map ABI structures must remain byte-packed");
static_assert(std::is_trivially_copyable<RoadInfo>::value,
              "legacy RoadInfo must remain directly serializable");

constexpr std::size_t kLegacyFixedPayloadBytes =
    sizeof(RoadInfo) * 100 +
    sizeof(Ponit_3D) * 1024 * 2 * 100 +     // Border_ponit
    sizeof(Ponit_3D) * 1024 * 20 * 100 +    // Lane_ponit
    sizeof(Ponit_3D) * 1024 * 300 +         // Reference_Line_ponit
    sizeof(Ponit_3D) * 1024 * 20 * 100 +    // RoadMark_ponit
    sizeof(int) * 1024 * 20 +               // lanenum
    sizeof(int) * 1024 * 10240 * 10 +       // successor_id
    sizeof(int) * 1024 * 10240 * 10 +       // predecessor_id
    sizeof(Ponit_3D) * 1024 * 20 * 300;     // Logic_Boundary_Point

static_assert(kLegacyFixedPayloadBytes == UINT64_C(1314379520),
              "legacy fixed payload size changed");

