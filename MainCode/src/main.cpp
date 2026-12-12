
/**
 * @file main.cpp
 * @brief OpenDRIVE高精地图解析与导航主程序
 * @details 本程序是一个完整的OpenDRIVE(.xodr)高精地图解析和路径规划系统，主要功能包括：
 *          1. 通过UDP接收地图文件名和起终点坐标
 *          2. 解析OpenDRIVE地图文件，提取道路、车道、交通设施等信息
 *          3. 生成道路参考线、车道线、边界线等的几何采样点
 *          4. 基于A*算法进行最短路径规划
 *          5. 通过共享内存和UDP将解析结果传递给其他进程
 * 
 *          运行环境：Linux（使用了POSIX共享内存和Socket接口）
 *          通信方式：UDP接收指令（端口8080），UDP发送ST坐标（端口9800/9801），
 *                    System V共享内存输出完整地图数据
 */

#include "../include/FindRoute.h"
#include "../include/LegacyMapData.h"
#include "../include/LegacyValueParsing.h"
#include "../include/LegacyLaneTopology.h"
#include "../include/MapRequestQueue.h"
#include "../include/SharedMemoryTransport.h"
#include "../include/tinyxml2.h"
#include "OpenDriveMap.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

/* ==================== 网络通信与共享内存头文件 ==================== */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

using namespace std;
using namespace tinyxml2;
using xodr = newmap::app::MapRequest;
using namespace newmap::legacy;

/* ==================== 全局数据数组 ==================== */

/**
 * @brief 车道编号数组
 * @details lanenum[roadId][index] = laneId
 *          第一维为道路ID，第二维为该道路上车道的顺序索引
 */
int lanenum[1024][20];

namespace
{
// The legacy payload exposes only the raw lane id. Sampling still needs the
// laneSection identity because the same id may be reused by every section and
// a lane may first appear after s=0. This producer-only metadata is not part
// of the shared-memory ABI.
struct SamplingLaneReference
{
    bool valid = false;
    double lane_section_s0 = 0.0;
    int lane_id = 0;
};

SamplingLaneReference sampling_lane_references[1024][20];
} // namespace

/**
 * @brief 车道后继关系三维数组
 * @details successor_id[roadId][laneId + roadId*10][index] = 后继车道ID(laneId + roadId*10)
 *          - 第一维：当前道路ID
 *          - 第二维：当前车道的唯一标识（laneId + roadId*10，避免不同道路的lane ID冲突）
 *          - 第三维：同一车道可能有多个后继（如交叉口分流），可叠加存储
 */
int successor_id[1024][10240][10];

/**
 * @brief 车道前驱关系三维数组
 * @details 结构与successor_id相同，存储的是前驱车道信息
 *          通过对successor_id做逆向映射生成
 */
int predecessor_id[1024][10240][10];

/**
 * @brief UDP接收数据结构
 * @details 定义了通过UDP接收的地图请求数据格式，
 *          包含地图文件名和起终点坐标
 * @note #pragma pack(1) 保证1字节对齐，确保网络传输数据包格式一致
 */
/* ==================== 线程同步变量 ==================== */
newmap::app::MapRequestQueue request_queue(16);

/**
 * @brief 参考线采样点数组
 * @details Reference_Line_ponit[roadId][pointIndex]
 *          存储每条道路参考线上的采样点，最多300个点/道路
 */
struct Ponit_3D Reference_Line_ponit[1024][300];

/**
 * @brief 车道标线（RoadMark）采样点数组
 * @details RoadMark_ponit[roadId][markId][pointIndex]
 *          - markId的映射规则：正数Lane ID直接使用，负数Lane ID加20（如-1+20=19）
 *          - 每条车道标线最多100个采样点
 */
struct Ponit_3D RoadMark_ponit[1024][20][100];

/**
 * @brief 车道中心线采样点数组
 * @details Lane_ponit[roadId][laneIndex][pointIndex]
 *          - laneIndex映射规则：正数Lane ID直接使用，负数Lane ID加20
 *          - 每条车道最多100个采样点
 */
struct Ponit_3D Lane_ponit[1024][20][100];

/**
 * @brief 道路边界线采样点数组
 * @details Border_ponit[roadId][sideIndex][pointIndex]
 *          - sideIndex: 0为左侧边界，1为右侧边界
 *          - 边界为最外侧车道向外偏移1.5m的位置
 */
struct Ponit_3D Border_ponit[1024][2][100];

/**
 * @brief 逻辑边界点数组
 * @details Logic_Boundary_Point[roadId][laneIndex][pointIndex]
 *          - 存储车道宽度变化的关键点（渐变段起止点、几何变化点等）
 *          - 用于精确表达车道边界的形状变化
 *          - 恒定宽度段只在起止点和几何变化点打点
 *          - 渐变段根据长度决定打点密度（<20m取两端点，>=20m每10m一个点）
 */
struct Ponit_3D Logic_Boundary_Point[1024][20][300];

struct Width width[1024][20][10]; // width[roadId][laneIndex][widthSegIndex]


/* ==================== 全局变量 ==================== */
struct RoadInfo roadinfo[100];          // 道路信息数组（最多100条道路）
std::map<int, int> myMap;               // 导航路径结果：{序号: 道路ID}

constexpr std::size_t kMainLegacyFixedPayloadBytes =
    sizeof(roadinfo) + sizeof(Border_ponit) + sizeof(Lane_ponit) +
    sizeof(Reference_Line_ponit) + sizeof(RoadMark_ponit) + sizeof(lanenum) +
    sizeof(successor_id) + sizeof(predecessor_id) + sizeof(Logic_Boundary_Point);
static_assert(kMainLegacyFixedPayloadBytes == kLegacyFixedPayloadBytes,
              "legacy shared-memory array dimensions or ABI changed");

/** @brief UDP发送的ST坐标数据包结构 */
#pragma pack(push, 1)
struct {
    STCoordinate startST_udp;  // 起点ST坐标
    STCoordinate goalST_udp;   // 终点ST坐标
} udpData;
#pragma pack(pop)

/**
 * @brief 通过UDP发送起终点ST坐标到本地9800端口
 * @details 将路径规划的起终点Frenet坐标发送给其他进程（如仿真器），
 *          使用UDP协议发送到127.0.0.1:9800
 * @return true：发送成功，false：发送失败
 */
bool sendSTCoordinatesUDP() {
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
        std::cerr << "Socket creation failed: " << strerror(errno) << std::endl;
        return false;
    }

    struct sockaddr_in serverAddr;
    memset(&serverAddr, 0, sizeof(serverAddr));
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_port = htons(9800);
    inet_pton(AF_INET, "127.0.0.1", &serverAddr.sin_addr);

    // 准备要发送的数据
    udpData.startST_udp = startST_global;
    udpData.goalST_udp = goalST_global;

    // 发送数据
    ssize_t sentBytes = sendto(sockfd, &udpData, sizeof(udpData), 0, 
                              (struct sockaddr*)&serverAddr, sizeof(serverAddr));
    
    if (sentBytes < 0) {
        std::cerr << "UDP send failed: " << strerror(errno) << std::endl;
        close(sockfd);
        return false;
    }

    std::cout << "ST坐标发送成功到 127.0.0.1:9800" << std::endl;
    std::cout << "Start ST: id=" << startST_global.id <<"Start ST: s=" << startST_global.s << ", t=" << startST_global.t << std::endl;
    std::cout << "Goal ST: id=" << goalST_global.id <<"Goal ST: s=" << goalST_global.s << ", t=" << goalST_global.t << std::endl;
    std::cout << "Sent " << sentBytes << " bytes" << std::endl;

    close(sockfd);
    return true;
}

/**
 * @brief 调试函数：打印车道标线和车道采样点的有效数据
 * @details 遍历RoadMark_ponit和Lane_ponit数组，输出所有非零（有效）数据点，
 *          同时输出roadinfo中所有有效道路的类型信息
 */
void printRoadMarkAndLanePoints() {
    // std::cout << "======= 开始打印RoadMark_ponit数据 =======\n";
    
    // // 打印RoadMark_ponit有效数据
    // for (int road_id = 0; road_id < 1024; road_id++) {
    //     bool road_has_data = false;
    //     for (int mark_id = 0; mark_id < 20; mark_id++) {
    //         bool mark_has_data = false;
    //         for (int point_idx = 0; point_idx < 100; point_idx++) {
    //             // 检查是否为有效数据点（通过检查坐标是否非零）
    //             if (RoadMark_ponit[road_id][mark_id][point_idx].x != 0 || 
    //                 RoadMark_ponit[road_id][mark_id][point_idx].y != 0 || 
    //                 RoadMark_ponit[road_id][mark_id][point_idx].z != 0) {
    //                 if (!road_has_data) {
    //                     std::cout << "道路ID: " << road_id << "\n";
    //                     road_has_data = true;
    //                 }
    //                 if (!mark_has_data) {
    //                     std::cout << "  标记ID: " << mark_id << "\n";
    //                     mark_has_data = true;
    //                 }
    //                 std::cout << "    点[" << point_idx << "]: "
    //                           << "roadid=" << RoadMark_ponit[road_id][mark_id][point_idx].roadid
    //                           << ", x=" << RoadMark_ponit[road_id][mark_id][point_idx].x
    //                           << ", y=" << RoadMark_ponit[road_id][mark_id][point_idx].y
    //                           << ", z=" << RoadMark_ponit[road_id][mark_id][point_idx].z
    //                           << ", s=" << RoadMark_ponit[road_id][mark_id][point_idx].s
    //                           << ", t=" << RoadMark_ponit[road_id][mark_id][point_idx].t
    //                           << "\n";
    //             }
    //         }
    //     }
    // }
    
    // std::cout << "======= RoadMark_ponit数据结束 =======\n\n";
    
    std::cout << "======= 开始打印Lane_ponit数据 =======\n";
    
    // 打印Lane_ponit有效数据
    for (int road_id = 0; road_id < 1024; road_id++) {
        bool road_has_data = false;
        for (int lane_id = 0; lane_id < 20; lane_id++) {
            bool lane_has_data = false;
            for (int point_idx = 0; point_idx < 100; point_idx++) {
                // 检查是否为有效数据点（通过检查坐标是否非零）
                if (Lane_ponit[road_id][lane_id][point_idx].x != 0 || 
                    Lane_ponit[road_id][lane_id][point_idx].y != 0 || 
                    Lane_ponit[road_id][lane_id][point_idx].z != 0) {
                    if (!road_has_data) {
                        std::cout << "道路ID: " << road_id << "\n";
                        road_has_data = true;
                    }
                    if (!lane_has_data) {
                        std::cout << "  车道ID: " << lane_id << "\n";
                        lane_has_data = true;
                    }
                    std::cout << "    点[" << point_idx << "]: "
                              << "roadid=" << Lane_ponit[road_id][lane_id][point_idx].roadid
                              << ", x=" << Lane_ponit[road_id][lane_id][point_idx].x
                              << ", y=" << Lane_ponit[road_id][lane_id][point_idx].y
                              << ", z=" << Lane_ponit[road_id][lane_id][point_idx].z
                              << ", s=" << Lane_ponit[road_id][lane_id][point_idx].s
                              << ", t=" << Lane_ponit[road_id][lane_id][point_idx].t
                              << "\n";
                }
            }
        }
    }
    
    std::cout << "======= Lane_ponit数据结束 =======\n";
    
    // 打印roadinfo中的全部有效type
    std::cout << "======= RoadInfo 中的有效道路类型 =======\n";
    for(int i = 0; i < 100; i++) {
        if(roadinfo[i].id != 0) {  // 检查是否为有效道路
            std::cout << "道路ID: " << roadinfo[i].id << ", 类型: " << roadinfo[i].type 
                      << ", 长度: " << roadinfo[i].length << std::endl;
        }
    }
    std::cout << "========================================\n";
}


/**
 * @brief 将解析数据写入System V共享内存
 * @details 将所有解析完成的地图数据按固定顺序写入共享内存，供其他进程读取。
 *          写入顺序：roadinfo -> myMap(路径) -> Border_ponit -> Lane_ponit ->
 *                    Reference_Line_ponit -> RoadMark_ponit -> lanenum ->
 *                    successor_id -> predecessor_id -> Logic_Boundary_Point
 *          旧负载字节顺序保持不变；独立控制段发布版本、偏移和奇偶世代号。
 *          写入完成后通过UDP发送小型ST坐标通知。逻辑边界点只走共享内存，
 *          因为其固定数据包远超UDP的最大报文长度。
 * @return true：写入成功，false：写入失败
 */
bool write_to_shared_memory() {
    newmap::ipc::LegacyPayloadView payload;
    payload.road_info = newmap::ipc::BufferOf(roadinfo);
    payload.route = &myMap;
    payload.border_points = newmap::ipc::BufferOf(Border_ponit);
    payload.lane_points = newmap::ipc::BufferOf(Lane_ponit);
    payload.reference_line_points = newmap::ipc::BufferOf(Reference_Line_ponit);
    payload.road_mark_points = newmap::ipc::BufferOf(RoadMark_ponit);
    payload.lane_numbers = newmap::ipc::BufferOf(lanenum);
    payload.successor_ids = newmap::ipc::BufferOf(successor_id);
    payload.predecessor_ids = newmap::ipc::BufferOf(predecessor_id);
    payload.logical_boundary_points = newmap::ipc::BufferOf(Logic_Boundary_Point);

    newmap::ipc::LegacyPayloadLayout layout;
    std::string error;
    if (!newmap::ipc::ComputeLegacyPayloadLayout(payload, &layout, &error)) {
        std::cerr << "共享内存布局计算失败: " << error << std::endl;
        return false;
    }

    newmap::ipc::SharedMemoryPublishOptions options;
    newmap::ipc::SharedMemoryPublishResult result;
    std::cout << "准备发布共享内存: " << layout.total_size << " bytes ("
              << (static_cast<double>(layout.total_size) / (1024.0 * 1024.0))
              << " MiB), route entries=" << layout.route_count << std::endl;
    if (!newmap::ipc::PublishSystemV(payload, options, &result, &error)) {
        if (!result.payload_committed) {
            std::cerr << "共享内存发布失败: " << error << std::endl;
            return false;
        }
        std::cerr << "警告: 共享内存已提交，但发布后清理失败: "
                  << error << std::endl;
    }

    std::cout << "共享内存发布成功: payload shmid=" << result.payload_shmid
              << ", control shmid=" << result.control_shmid
              << ", generation=" << result.committed_sequence
              << ", payload=" << result.payload_size
              << ", capacity=" << result.payload_capacity << " bytes"
              << ", cleanup=" << (result.cleanup_complete ? "complete" : "incomplete")
              << std::endl;
    if (!sendSTCoordinatesUDP())
        std::cerr << "警告: 地图已发布，但ST坐标UDP通知发送失败" << std::endl;
    return true;
}

namespace
{
constexpr int kLegacyRoadIdCapacity =
    static_cast<int>(sizeof(lanenum) / sizeof(lanenum[0]));
constexpr int kLegacyRoadInfoCapacity =
    static_cast<int>(sizeof(roadinfo) / sizeof(roadinfo[0]));
constexpr int kLegacyLaneCapacity =
    static_cast<int>(sizeof(roadinfo[0].lane) / sizeof(roadinfo[0].lane[0]));
constexpr int kLegacyWidthCapacity =
    static_cast<int>(sizeof(roadinfo[0].lane[0].width) /
                     sizeof(roadinfo[0].lane[0].width[0]));
constexpr int kLegacyLaneKeyCapacity =
    static_cast<int>(sizeof(successor_id[0]) / sizeof(successor_id[0][0]));
constexpr int kLegacyTopologyConnectionCapacity =
    static_cast<int>(sizeof(successor_id[0][0]) /
                     sizeof(successor_id[0][0][0]));
constexpr int kLegacyReferenceGeometryCapacity =
    static_cast<int>(sizeof(roadinfo[0].st_yaw) / sizeof(roadinfo[0].st_yaw[0]));
constexpr int kLegacyTrafficLightCapacity =
    static_cast<int>(sizeof(roadinfo[0].TrafficLight) /
                     sizeof(roadinfo[0].TrafficLight[0]));
constexpr int kLegacyTrafficSignCapacity =
    static_cast<int>(sizeof(roadinfo[0].TrafficSign) /
                     sizeof(roadinfo[0].TrafficSign[0]));
constexpr int kLegacyTrafficObjectCapacity =
    static_cast<int>(sizeof(roadinfo[0].TrafficObj) /
                     sizeof(roadinfo[0].TrafficObj[0]));
constexpr int kLegacySignalLaneCapacity =
    static_cast<int>(sizeof(roadinfo[0].TrafficLight[0].lane_id_tfc_light) /
                     sizeof(roadinfo[0].TrafficLight[0].lane_id_tfc_light[0]));
constexpr double kLegacyReferenceLineTolerance = 0.05;
constexpr double kLegacyLaneSamplingTolerance = 0.05;
constexpr int kSamplingRoadCapacity = 1024;
constexpr int kSamplingLaneCapacity = 20;
constexpr int kDensePointCapacity = 100;
constexpr int kLogicPointCapacity = 300;

enum class DenseLaneSamplingMode
{
    OuterBoundary,
    LaneCenter
};

struct LegacyRoadSlot
{
    int roadinfo_index = -1;
    std::string source_road_id;
    // A raw lane id is only unique within one laneSection.  Keeping s0 in the
    // key prevents a later section's lane -1, for example, from receiving the
    // first section's speed.
    std::map<std::pair<double, int>, int> lane_slots;
};

using LegacyRoadSlotMap = std::unordered_map<int, LegacyRoadSlot>;

bool parse_lane_speed_kmh(const XMLElement& speed_element,
                          double& speed_kmh)
{
    return parse_speed_kmh(speed_element.Attribute("max"),
                           speed_element.Attribute("unit"), speed_kmh);
}

bool legacy_v1_validation_failure(std::string* error, const std::string& message)
{
    if (error)
        *error = message;
    return false;
}

bool validate_legacy_v1_topology(const odr::RoutingGraph& graph,
                                 std::string* error)
{
    for (const auto& lane_successors : graph.lane_key_to_successors)
    {
        const std::vector<odr::LaneKey> successors =
            graph.get_lane_successors(lane_successors.first);
        if (successors.size() >
            static_cast<std::size_t>(kLegacyTopologyConnectionCapacity))
        {
            std::ostringstream message;
            message << "lane " << lane_successors.first.to_string()
                    << " has " << successors.size()
                    << " routing successors, exceeding legacy V1 capacity "
                    << kLegacyTopologyConnectionCapacity;
            return legacy_v1_validation_failure(error, message.str());
        }
    }
    for (const auto& lane_predecessors : graph.lane_key_to_predecessors)
    {
        const std::vector<odr::LaneKey> predecessors =
            graph.get_lane_predecessors(lane_predecessors.first);
        if (predecessors.size() >
            static_cast<std::size_t>(kLegacyTopologyConnectionCapacity))
        {
            std::ostringstream message;
            message << "lane " << lane_predecessors.first.to_string()
                    << " has " << predecessors.size()
                    << " routing predecessors, exceeding legacy V1 capacity "
                    << kLegacyTopologyConnectionCapacity;
            return legacy_v1_validation_failure(error, message.str());
        }
    }
    return true;
}

bool get_legacy_reference_line_positions(const odr::Road& road,
                                         std::set<double>* positions,
                                         std::string* error)
{
    if (positions == nullptr)
        return legacy_v1_validation_failure(
            error, "reference-line position output must not be null");
    try
    {
        *positions = road.ref_line.approximate_linear(
            kLegacyReferenceLineTolerance, 0.0, road.length);
    }
    catch (const std::exception& exception)
    {
        return legacy_v1_validation_failure(
            error, "road " + road.id +
                       " reference-line sampling failed: " + exception.what());
    }
    if (positions->size() < 2)
        return legacy_v1_validation_failure(
            error, "road " + road.id +
                       " reference line did not produce both endpoints");
    if (positions->size() >
        static_cast<std::size_t>(kLegacyReferenceGeometryCapacity))
    {
        std::ostringstream message;
        message << "road " << road.id << " requires " << positions->size()
                << " reference-line points at "
                << kLegacyReferenceLineTolerance
                << " m tolerance, exceeding legacy V1 capacity "
                << kLegacyReferenceGeometryCapacity;
        return legacy_v1_validation_failure(error, message.str());
    }
    return true;
}

bool get_legacy_lane_sampling_positions(
    const odr::Road& road,
    const odr::LaneSection& lane_section,
    const odr::Lane& lane,
    const DenseLaneSamplingMode mode,
    std::set<double>* positions,
    std::string* error)
{
    if (positions == nullptr)
        return legacy_v1_validation_failure(
            error, "lane-sampling position output must not be null");
    try
    {
        const double section_end = road.get_lanesection_end(lane_section);
        *positions = road.approximate_lane_border_linear(
            lane, lane_section.s0, section_end,
            kLegacyLaneSamplingTolerance, true);
        if (mode == DenseLaneSamplingMode::LaneCenter)
        {
            const std::set<double> inner =
                road.approximate_lane_border_linear(
                    lane, lane_section.s0, section_end,
                    kLegacyLaneSamplingTolerance, false);
            positions->insert(inner.begin(), inner.end());
        }
    }
    catch (const std::exception& exception)
    {
        std::ostringstream message;
        message << "road " << road.id << ", laneSection "
                << lane_section.s0 << ", lane " << lane.id
                << " geometry sampling failed: " << exception.what();
        return legacy_v1_validation_failure(error, message.str());
    }
    if (positions->size() < 2)
    {
        std::ostringstream message;
        message << "road " << road.id << ", laneSection "
                << lane_section.s0 << ", lane " << lane.id
                << " did not produce both boundary endpoints";
        return legacy_v1_validation_failure(error, message.str());
    }
    return true;
}

bool legacy_signal_applies_to_lane(const odr::Road& road,
                                   const odr::RoadSignal& signal,
                                   const odr::Lane& lane)
{
    // Lane 0 is the reference-line separator, not a traversable lane to which
    // a signal can be assigned.
    if (lane.id == 0)
        return false;

    // OpenDRIVE defines a signal without <validity> as valid for every lane.
    // Multiple validity ranges form a union; iterating actual lanes below
    // naturally de-duplicates overlapping ranges.
    bool in_validity = signal.lane_validities.empty();
    for (const odr::LaneValidityRecord& validity : signal.lane_validities)
    {
        if (lane.id >= validity.from_lane && lane.id <= validity.to_lane)
        {
            in_validity = true;
            break;
        }
    }
    if (!in_validity)
        return false;

    if (signal.orientation.empty() || signal.orientation == "none")
        return true;

    const bool travels_in_positive_s =
        road.left_hand_traffic ? lane.id > 0 : lane.id < 0;
    if (signal.orientation == "+")
        return travels_in_positive_s;
    if (signal.orientation == "-")
        return !travels_in_positive_s;
    return false;
}

std::vector<int> get_legacy_signal_lane_ids(const odr::Road& road,
                                            const odr::RoadSignal& signal)
{
    std::vector<int> lane_ids;
    if (road.s_to_lanesection.empty() || !std::isfinite(signal.s0) ||
        signal.s0 < 0.0 || signal.s0 > road.length)
        return lane_ids;

    const double section_s0 = road.get_lanesection_s0(signal.s0);
    if (!std::isfinite(section_s0))
        return lane_ids;
    const auto section = road.s_to_lanesection.find(section_s0);
    if (section == road.s_to_lanesection.end())
        return lane_ids;

    for (const auto& lane_entry : section->second.id_to_lane)
    {
        if (legacy_signal_applies_to_lane(road, signal, lane_entry.second))
            lane_ids.push_back(lane_entry.first);
    }
    return lane_ids;
}

bool validate_legacy_signal_lane_validity(const odr::Road& road,
                                          const odr::RoadSignal& signal,
                                          std::string* error)
{
    if (!std::isfinite(signal.s0) || signal.s0 < 0.0 ||
        signal.s0 > road.length)
    {
        std::ostringstream message;
        message << "road " << road.id << ", signal " << signal.id
                << " is outside the road s extent";
        return legacy_v1_validation_failure(error, message.str());
    }
    if (!std::isfinite(signal.t0) || !std::isfinite(signal.zOffset) ||
        !std::isfinite(signal.value) || !std::isfinite(signal.height) ||
        !std::isfinite(signal.width) || !std::isfinite(signal.hOffset) ||
        !std::isfinite(signal.pitch) || !std::isfinite(signal.roll) ||
        signal.height < 0.0 || signal.width < 0.0)
    {
        std::ostringstream message;
        message << "road " << road.id << ", signal " << signal.id
                << " contains non-finite or negative geometry/value data";
        return legacy_v1_validation_failure(error, message.str());
    }
    if (signal.orientation != "+" && signal.orientation != "-" &&
        signal.orientation != "none" && !signal.orientation.empty())
    {
        std::ostringstream message;
        message << "road " << road.id << ", signal " << signal.id
                << " has unsupported orientation '" << signal.orientation << "'";
        return legacy_v1_validation_failure(error, message.str());
    }

    for (const odr::LaneValidityRecord& validity : signal.lane_validities)
    {
        if (validity.from_lane > validity.to_lane)
        {
            std::ostringstream message;
            message << "road " << road.id << ", signal " << signal.id
                    << " has reversed lane validity [" << validity.from_lane
                    << ", " << validity.to_lane << "]";
            return legacy_v1_validation_failure(error, message.str());
        }
    }

    const std::vector<int> lane_ids = get_legacy_signal_lane_ids(road, signal);
    if (lane_ids.size() > static_cast<std::size_t>(kLegacySignalLaneCapacity))
    {
        std::ostringstream message;
        message << "road " << road.id << ", signal " << signal.id
                << " applies to " << lane_ids.size()
                << " lanes, exceeding the legacy V1 "
                << kLegacySignalLaneCapacity << "-lane list";
        return legacy_v1_validation_failure(error, message.str());
    }
    return true;
}

bool validate_legacy_v1_roads(const std::vector<odr::Road>& roads,
                              std::string* error)
{
    if (error)
        error->clear();
    if (roads.empty())
        return legacy_v1_validation_failure(
            error, "legacy V1 publication requires at least one road");
    if (roads.size() > static_cast<std::size_t>(kLegacyRoadInfoCapacity))
    {
        std::ostringstream message;
        message << "map contains " << roads.size()
                << " roads, exceeding RoadInfo capacity "
                << kLegacyRoadInfoCapacity;
        return legacy_v1_validation_failure(error, message.str());
    }

    std::unordered_map<int, std::string> numeric_road_ids;
    std::unordered_map<long long, std::pair<int, int>> lane_key_owners;
    for (const odr::Road& road : roads)
    {
        int road_id = -1;
        if (!parse_strict_legacy_int(road.id, road_id) ||
            road_id <= 0 || road_id >= kLegacyRoadIdCapacity)
        {
            std::ostringstream message;
            message << "road id '" << road.id << "' is not in the legacy V1 range [1, "
                    << (kLegacyRoadIdCapacity - 1)
                    << "]; id 0 is reserved as the empty-slot sentinel";
            return legacy_v1_validation_failure(error, message.str());
        }
        if (road.id != std::to_string(road_id))
        {
            std::ostringstream message;
            message << "road id '" << road.id
                    << "' is not canonical decimal text and would lose identity in legacy V1";
            return legacy_v1_validation_failure(error, message.str());
        }
        const auto inserted = numeric_road_ids.emplace(road_id, road.id);
        if (!inserted.second)
        {
            std::ostringstream message;
            message << "road ids '" << inserted.first->second << "' and '"
                    << road.id << "' collapse to numeric id " << road_id
                    << " in legacy V1";
            return legacy_v1_validation_failure(error, message.str());
        }

        if (!road.s_to_type.empty())
        {
            if (std::abs(road.s_to_type.begin()->first) > 1e-9)
                return legacy_v1_validation_failure(
                    error, "road " + road.id +
                               " type does not begin at s=0 and cannot be represented by the single legacy type field");
            const std::string& type = road.s_to_type.begin()->second;
            for (const auto& type_entry : road.s_to_type)
                if (type_entry.second != type)
                    return legacy_v1_validation_failure(
                        error, "road " + road.id +
                                   " changes road type, but legacy V1 stores only one type");
        }
        if (!road.s_to_speed.empty())
        {
            if (std::abs(road.s_to_speed.begin()->first) > 1e-9)
                return legacy_v1_validation_failure(
                    error, "road " + road.id +
                               " speed does not begin at s=0 and cannot be represented by legacy V1");
            double first_speed = 0.0;
            if (!parse_road_speed_kmh(road.s_to_speed.begin()->second,
                                      first_speed))
                return legacy_v1_validation_failure(
                    error, "road " + road.id +
                               " has a non-numeric or unsupported road speed");
            for (const auto& speed_entry : road.s_to_speed)
            {
                double speed = 0.0;
                if (!parse_road_speed_kmh(speed_entry.second, speed) ||
                    std::abs(speed - first_speed) > 1e-9)
                    return legacy_v1_validation_failure(
                        error, "road " + road.id +
                                   " changes road speed, but legacy V1 stores only one effective speed per lane");
            }
        }

        if (road.ref_line.s0_to_geometry.size() >
            static_cast<std::size_t>(kLegacyReferenceGeometryCapacity))
        {
            std::ostringstream message;
            message << "road " << road.id << " contains "
                    << road.ref_line.s0_to_geometry.size()
                    << " reference geometries, exceeding RoadInfo::st_yaw capacity "
                    << kLegacyReferenceGeometryCapacity;
            return legacy_v1_validation_failure(error, message.str());
        }
        std::set<double> reference_positions;
        if (!get_legacy_reference_line_positions(road, &reference_positions,
                                                 error))
            return false;
        if (reference_positions.size() >
            static_cast<std::size_t>(kDensePointCapacity))
        {
            std::ostringstream message;
            message << "road " << road.id << " requires "
                    << reference_positions.size()
                    << " reference-line points at "
                    << kLegacyReferenceLineTolerance
                    << " m tolerance, but the legacy RoadMark slot 0 holds only "
                    << kDensePointCapacity;
            return legacy_v1_validation_failure(error, message.str());
        }

        // RoadInfo::Lane and every geometry sampling array omit laneSection s
        // ranges. Publishing more than one section would therefore create lane
        // records whose longitudinal validity cannot be decoded by a reader.
        if (road.s_to_lanesection.size() != 1)
        {
            std::ostringstream message;
            message << "road " << road.id << " contains "
                    << road.s_to_lanesection.size()
                    << " laneSections; legacy V1 has no laneSection dimension";
            return legacy_v1_validation_failure(error, message.str());
        }

        int roadinfo_lane_count = 0;
        int sampling_lane_count = 0;
        std::unordered_map<int, int> sampling_slot_owners;
        std::unordered_map<int, int> lane_section_occurrences;
        for (const auto& section_entry : road.s_to_lanesection)
        {
            const odr::LaneSection& lane_section = section_entry.second;
            int left_border_count = 0;
            int right_border_count = 0;
            for (const auto& lane_entry : lane_section.id_to_lane)
            {
                const odr::Lane& lane = lane_entry.second;
                const std::string lane_id_text =
                    lane.xml_node.attribute("id").as_string("");
                int parsed_lane_id = 0;
                if (!parse_strict_legacy_int(lane_id_text, parsed_lane_id) ||
                    parsed_lane_id != lane.id ||
                    lane_id_text != std::to_string(lane.id))
                {
                    std::ostringstream message;
                    message << "road " << road.id << ", laneSection "
                            << lane_section.s0 << " has non-canonical lane id '"
                            << lane_id_text << "'";
                    return legacy_v1_validation_failure(error, message.str());
                }
                if (lane.id <= -kLegacyLaneCapacity ||
                    lane.id >= kLegacyLaneCapacity)
                {
                    std::ostringstream message;
                    message << "road " << road.id << ", laneSection "
                            << lane_section.s0 << ", lane " << lane.id
                            << " is outside the legacy sampling range (-"
                            << kLegacyLaneCapacity << ", " << kLegacyLaneCapacity << ")";
                    return legacy_v1_validation_failure(error, message.str());
                }
                if (lane.type == "border" && lane.id != 0)
                {
                    int& side_count =
                        lane.id > 0 ? left_border_count : right_border_count;
                    if (++side_count > 1)
                    {
                        std::ostringstream message;
                        message << "road " << road.id << ", laneSection "
                                << lane_section.s0
                                << " has multiple border lanes on the "
                                << (lane.id > 0 ? "left" : "right")
                                << " side, but legacy V1 stores only one border per side";
                        return legacy_v1_validation_failure(error,
                                                            message.str());
                    }
                }

                ++roadinfo_lane_count;
                if (roadinfo_lane_count > kLegacyLaneCapacity)
                {
                    std::ostringstream message;
                    message << "road " << road.id << " contains "
                            << roadinfo_lane_count
                            << " lane records across laneSections, exceeding RoadInfo capacity "
                            << kLegacyLaneCapacity;
                    return legacy_v1_validation_failure(error, message.str());
                }
                if (lane.id != 0 && ++sampling_lane_count > kLegacyLaneCapacity)
                {
                    std::ostringstream message;
                    message << "road " << road.id << " contains "
                            << sampling_lane_count
                            << " sampled lane records across laneSections, exceeding legacy capacity "
                            << kLegacyLaneCapacity;
                    return legacy_v1_validation_failure(error, message.str());
                }
                if (lane.id != 0)
                {
                    const int sampling_slot = lane.id > 0
                                                  ? lane.id
                                                  : kLegacyLaneCapacity + lane.id;
                    const auto slot_owner =
                        sampling_slot_owners.emplace(sampling_slot, lane.id);
                    if (!slot_owner.second && slot_owner.first->second != lane.id)
                    {
                        std::ostringstream message;
                        message << "road " << road.id << " lanes "
                                << slot_owner.first->second << " and " << lane.id
                                << " both map to legacy sampling slot "
                                << sampling_slot;
                        return legacy_v1_validation_failure(error, message.str());
                    }
                    ++lane_section_occurrences[lane.id];
                }

                const long long lane_key = static_cast<long long>(road_id) * 10 + lane.id;
                if (lane_key <= 0 || lane_key >= kLegacyLaneKeyCapacity)
                {
                    std::ostringstream message;
                    message << "road " << road.id << ", lane " << lane.id
                            << " encodes to topology key " << lane_key
                            << ", outside the legacy V1 range [1, "
                            << (kLegacyLaneKeyCapacity - 1) << "]";
                    return legacy_v1_validation_failure(error, message.str());
                }
                const std::pair<int, int> lane_identity(road_id, lane.id);
                const auto key_owner = lane_key_owners.emplace(lane_key, lane_identity);
                if (!key_owner.second && key_owner.first->second != lane_identity)
                {
                    std::ostringstream message;
                    message << "road/lane " << road_id << "/" << lane.id
                            << " and " << key_owner.first->second.first << "/"
                            << key_owner.first->second.second
                            << " both encode to legacy topology key " << lane_key;
                    return legacy_v1_validation_failure(error, message.str());
                }

                const odr::CubicSpline effective_width =
                    get_effective_lane_width(lane_section, lane);
                if (effective_width.s0_to_poly.size() >
                    static_cast<std::size_t>(kLegacyWidthCapacity))
                {
                    std::ostringstream message;
                    message << "road " << road.id << ", laneSection "
                            << lane_section.s0 << ", lane " << lane.id
                            << " has " << effective_width.s0_to_poly.size()
                            << " effective width segments, exceeding legacy V1 capacity "
                            << kLegacyWidthCapacity;
                    return legacy_v1_validation_failure(error, message.str());
                }
                bool have_constant_width = false;
                double constant_width = 0.0;
                for (const auto& width_entry : effective_width.s0_to_poly)
                {
                    const odr::Poly3& polynomial = width_entry.second;
                    if (polynomial.b != 0.0 || polynomial.c != 0.0 ||
                        polynomial.d != 0.0 ||
                        (have_constant_width &&
                         std::abs(polynomial.a - constant_width) > 1e-9))
                    {
                        std::ostringstream message;
                        message << "road " << road.id << ", laneSection "
                                << lane_section.s0 << ", lane " << lane.id
                                << " has longitudinally varying width, but legacy RoadInfo stores no width sOffset/count";
                        return legacy_v1_validation_failure(error,
                                                            message.str());
                    }
                    have_constant_width = true;
                    constant_width = polynomial.a;
                }

                bool have_lane_speed = false;
                double lane_speed = 0.0;
                for (const pugi::xml_node speed_node :
                     lane.xml_node.children("speed"))
                {
                    double s_offset = 0.0;
                    double parsed_speed = 0.0;
                    const pugi::xml_attribute unit_attribute =
                        speed_node.attribute("unit");
                    if (!parse_strict_finite_double(
                            speed_node.attribute("sOffset").value(),
                            s_offset) ||
                        !parse_speed_kmh(
                            speed_node.attribute("max").value(),
                            unit_attribute ? unit_attribute.value() : nullptr,
                            parsed_speed) ||
                        (!have_lane_speed && std::abs(s_offset) > 1e-9) ||
                        (have_lane_speed &&
                         std::abs(parsed_speed - lane_speed) > 1e-9))
                    {
                        std::ostringstream message;
                        message << "road " << road.id << ", laneSection "
                                << lane_section.s0 << ", lane " << lane.id
                                << " has a changing, delayed, or unsupported speed that legacy V1 cannot locate longitudinally";
                        return legacy_v1_validation_failure(error,
                                                            message.str());
                    }
                    have_lane_speed = true;
                    lane_speed = parsed_speed;
                }

                const odr::RoadMarkGroup* first_roadmark = nullptr;
                for (const odr::RoadMarkGroup& roadmark :
                     lane.roadmark_groups)
                {
                    if ((first_roadmark == nullptr &&
                         std::abs(roadmark.s_offset) > 1e-9) ||
                        (first_roadmark != nullptr &&
                         (roadmark.type != first_roadmark->type ||
                          roadmark.color != first_roadmark->color ||
                          std::abs(roadmark.width - first_roadmark->width) >
                              1e-9 ||
                          std::abs(roadmark.height - first_roadmark->height) >
                              1e-9)))
                    {
                        std::ostringstream message;
                        message << "road " << road.id << ", laneSection "
                                << lane_section.s0 << ", lane " << lane.id
                                << " changes road-mark summary, but legacy RoadInfo stores only one unlocated roadMark";
                        return legacy_v1_validation_failure(error,
                                                            message.str());
                    }
                    if (first_roadmark == nullptr)
                        first_roadmark = &roadmark;
                }
            }
        }

        for (const auto& lane_occurrence : lane_section_occurrences)
        {
            if (lane_occurrence.second <= 1)
                continue;
            std::ostringstream message;
            message << "road " << road.id << " reuses lane "
                    << lane_occurrence.first << " in "
                    << lane_occurrence.second
                    << " laneSections; legacy V1 has no laneSection dimension";
            return legacy_v1_validation_failure(error, message.str());
        }

        // The fixed point arrays have no count/overflow marker. Compute the
        // exact adaptive sample set before publication and reject the complete
        // frame if any lane would otherwise be truncated.
        for (const auto& section_entry : road.s_to_lanesection)
        {
            const odr::LaneSection& lane_section = section_entry.second;
            for (const auto& lane_entry : lane_section.id_to_lane)
            {
                const odr::Lane& lane = lane_entry.second;
                if (lane.id == 0)
                    continue;
                for (const DenseLaneSamplingMode mode :
                     {DenseLaneSamplingMode::OuterBoundary,
                      DenseLaneSamplingMode::LaneCenter})
                {
                    std::set<double> positions;
                    if (!get_legacy_lane_sampling_positions(
                            road, lane_section, lane, mode, &positions, error))
                        return false;
                    if (positions.size() >
                        static_cast<std::size_t>(kDensePointCapacity))
                    {
                        std::ostringstream message;
                        message << "road " << road.id << ", laneSection "
                                << lane_section.s0 << ", lane " << lane.id
                                << " requires " << positions.size()
                                << (mode == DenseLaneSamplingMode::LaneCenter
                                        ? " lane-center"
                                        : " outer-boundary")
                                << " points at "
                                << kLegacyLaneSamplingTolerance
                                << " m tolerance, exceeding legacy V1 capacity "
                                << kDensePointCapacity;
                        return legacy_v1_validation_failure(error,
                                                            message.str());
                    }
                }
            }
        }

        int traffic_light_count = 0;
        int traffic_sign_count = 0;
        int traffic_object_count = 0;
        std::set<int> traffic_light_ids;
        std::set<int> traffic_sign_ids;
        std::set<int> traffic_object_ids;
        for (const odr::RoadSignal& signal : road.get_road_signals())
        {
            if (!validate_legacy_signal_lane_validity(road, signal, error))
                return false;

            int numeric_value = 0;
            if (signal.is_dynamic)
            {
                if (!parse_strict_legacy_int(signal.id, numeric_value) ||
                    numeric_value == 0 ||
                    signal.id != std::to_string(numeric_value) ||
                    !traffic_light_ids.insert(numeric_value).second)
                {
                    return legacy_v1_validation_failure(
                        error, "road " + road.id + ", traffic light id '" +
                                   signal.id +
                                   "' is zero, non-canonical, duplicated, or not a legacy integer");
                }
                if (++traffic_light_count > kLegacyTrafficLightCapacity)
                {
                    return legacy_v1_validation_failure(
                        error, "road " + road.id + " exceeds legacy traffic-light capacity " +
                                   std::to_string(kLegacyTrafficLightCapacity));
                }
            }
            else if (signal.height > 0.0)
            {
                int subtype = 0;
                if (!parse_strict_legacy_int(signal.id, numeric_value) ||
                    numeric_value == 0 ||
                    signal.id != std::to_string(numeric_value) ||
                    !traffic_sign_ids.insert(numeric_value).second ||
                    !parse_strict_legacy_int(signal.subtype, subtype))
                {
                    return legacy_v1_validation_failure(
                        error, "road " + road.id + ", traffic-sign id/subtype '" +
                                   signal.id + "/" + signal.subtype +
                                   "' is zero, non-canonical, duplicated, or not representable as legacy integers");
                }
                if (++traffic_sign_count > kLegacyTrafficSignCapacity)
                {
                    return legacy_v1_validation_failure(
                        error, "road " + road.id + " exceeds legacy traffic-sign capacity " +
                                   std::to_string(kLegacyTrafficSignCapacity));
                }
            }
            else
            {
                int type = 0;
                if (!parse_strict_legacy_int(signal.id, numeric_value) ||
                    numeric_value == 0 ||
                    signal.id != std::to_string(numeric_value) ||
                    !traffic_object_ids.insert(numeric_value).second ||
                    !parse_strict_legacy_int(signal.type, type))
                {
                    return legacy_v1_validation_failure(
                        error, "road " + road.id + ", ground-marking id/type '" +
                                   signal.id + "/" + signal.type +
                                   "' is zero, non-canonical, duplicated, or not representable as legacy integers");
                }
                if (++traffic_object_count > kLegacyTrafficObjectCapacity)
                {
                    return legacy_v1_validation_failure(
                        error, "road " + road.id + " exceeds legacy ground-marking capacity " +
                                   std::to_string(kLegacyTrafficObjectCapacity));
                }
            }
        }
    }
    return true;
}

bool validate_legacy_v1_map(const odr::OpenDriveMap& map, std::string* error)
{
    if (!map.is_valid())
        return legacy_v1_validation_failure(error, map.get_parse_error());
    if (!validate_legacy_v1_roads(map.get_roads(), error))
        return false;
    return validate_legacy_v1_topology(map.get_routing_graph(), error);
}

bool encode_legacy_v1_route(const std::vector<RouteRoad>& route,
                            std::map<int, int>* output,
                            std::string* error)
{
    if (error)
        error->clear();
    if (output == nullptr)
        return legacy_v1_validation_failure(
            error, "legacy route output must not be null");
    output->clear();
    if (route.empty())
        return legacy_v1_validation_failure(
            error, "route search did not produce a drivable path");
    if (route.size() > 1024U)
        return legacy_v1_validation_failure(
            error, "route exceeds the legacy shared-memory 1024-entry limit");

    for (std::size_t index = 0; index < route.size(); ++index)
    {
        const RouteRoad& traversal = route[index];
        int road_id = 0;
        if (!parse_strict_legacy_int(traversal.road_id, road_id) ||
            traversal.road_id != std::to_string(road_id) || road_id <= 0 ||
            road_id >= kLegacyRoadIdCapacity)
        {
            return legacy_v1_validation_failure(
                error, "route road id '" + traversal.road_id +
                           "' is not canonical or representable in legacy V1");
        }
        if (!traversal.increasing_s)
        {
            return legacy_v1_validation_failure(
                error, "route traverses road " + traversal.road_id +
                           " toward decreasing OpenDRIVE s, but legacy V1 stores no direction bit");
        }
        output->emplace(static_cast<int>(index), road_id);
    }
    return true;
}

void store_legacy_lane_widths(const odr::Road& road,
                              const odr::LaneSection& lane_section,
                              const odr::Lane& lane,
                              Lane& destination)
{
    const odr::CubicSpline lane_width = get_effective_lane_width(lane_section, lane);
    const double section_end = road.get_lanesection_end(lane_section);
    int destination_index = 0;
    bool capacity_reported = false;

    for (auto polynomial = lane_width.s0_to_poly.begin();
         polynomial != lane_width.s0_to_poly.end(); ++polynomial)
    {
        const double segment_start = std::max(lane_section.s0, polynomial->first);
        auto next_polynomial = polynomial;
        ++next_polynomial;
        const double segment_end = std::min(
            section_end,
            next_polynomial == lane_width.s0_to_poly.end()
                ? section_end
                : next_polynomial->first);
        if (segment_start > section_end || segment_end < segment_start)
            continue;
        if (destination_index >= kLegacyWidthCapacity)
        {
            if (!capacity_reported)
            {
                std::cerr << "Legacy RoadInfo width capacity ("
                          << kLegacyWidthCapacity << ") exceeded on road "
                          << road.id << ", laneSection " << lane_section.s0
                          << ", lane " << lane.id << std::endl;
                capacity_reported = true;
            }
            break;
        }

        const double maximum = polynomial->second.get_max(segment_start, segment_end);
        if (std::isfinite(maximum))
            destination.width[destination_index] = maximum;
        ++destination_index;
    }
}
} // namespace

/**
 * @brief 从OpenDRIVE XML文件中解析补充信息
 * @details geometry 元数据来自已规范化的 OpenDriveMap 模型；tinyxml2
 *          只补充历史结构仍需保留的原始车道宽度和速度字段。
 *          解析内容：
 *          1. planView/geometry中的s、hdg、x、y → 存入roadinfo.st_yaw
 *          2. lane/width中的多项式系数 → 存入全局width数组
 *          3. lane/speed中的限速值 → 存入roadinfo.lane.speed
 * @param filename OpenDRIVE文件路径
 * @param road_slots 本次getlaneinfo调用生成的road/laneSection/lane槽位映射
 */
void getxmlinfo(const std::string& filename, const LegacyRoadSlotMap& road_slots) {
    const odr::OpenDriveMap normalized_map(filename);
    if (!normalized_map.is_valid())
    {
        std::cerr << "Cannot build XML supplements from invalid OpenDRIVE: "
                  << normalized_map.get_parse_error() << std::endl;
        return;
    }
    XMLDocument doc;
    // Load the OpenDRIVE file
    XMLError load_result = doc.LoadFile(filename.c_str());
    if (load_result != XML_SUCCESS) {
        std::cerr << "Failed to load OpenDRIVE XML '" << filename
                  << "': " << doc.ErrorStr() << std::endl;
        return;
    }

    XMLElement* root = doc.RootElement();
    if (!root || std::string(root->Name()) != "OpenDRIVE") {
        std::cerr << "OpenDRIVE XML root is missing or invalid in '"
                  << filename << "'" << std::endl;
        return;
    }
    
    // 首先遍历所有道路，获取基本信息
    for (XMLElement* road = root->FirstChildElement("road"); road; road = road->NextSiblingElement("road")) {
        const char* road_id_text = road->Attribute("id");
        int roadid = -1;
        if (!parse_strict_legacy_int(road_id_text, roadid) || roadid < 0 ||
            roadid >= kLegacyRoadIdCapacity)
        {
            std::cerr << "Legacy arrays cannot represent road id '"
                      << (road_id_text ? road_id_text : "<missing>") << "'" << std::endl;
            continue;
        }

        const auto road_slot = road_slots.find(roadid);
        if (road_slot == road_slots.end() ||
            road_slot->second.source_road_id != (road_id_text ? road_id_text : "") ||
            road_slot->second.roadinfo_index < 0 ||
            road_slot->second.roadinfo_index >= kLegacyRoadInfoCapacity)
        {
            std::cerr << "No RoadInfo slot was created for road " << roadid
                      << "; XML supplements are omitted" << std::endl;
            continue;
        }
        const int target_index = road_slot->second.roadinfo_index;
        RoadInfo& road_output = roadinfo[target_index];
        int nums = 0;
        bool has_road_speed = false;
        double road_speed_kmh = 0.0;
        for (XMLElement* road_type = road->FirstChildElement("type");
             road_type; road_type = road_type->NextSiblingElement("type"))
        {
            XMLElement* speed = road_type->FirstChildElement("speed");
            double parsed_speed = 0.0;
            if (speed && parse_lane_speed_kmh(*speed, parsed_speed))
            {
                road_speed_kmh = parsed_speed;
                has_road_speed = true;
                break;
            }
        }
        
        // Use the same normalized geometry set as validation, routing and
        // reference-line sampling. Raw XML may contain zero-length exporter
        // placeholders that are intentionally absent from this model.
        const auto normalized_road = normalized_map.id_to_road.find(
            road_id_text ? road_id_text : "");
        if (normalized_road != normalized_map.id_to_road.end()) {
            int st_yaw_index = 0;
            for (const auto& geometry :
                 normalized_road->second.ref_line.s0_to_geometry) {
                if (st_yaw_index >= kLegacyReferenceGeometryCapacity)
                    break; // validate_legacy_v1_map rejects this before here.
                const double s = geometry.first;
                const odr::Vec3D xyz =
                    normalized_road->second.ref_line.get_xyz(s);
                const odr::Vec3D gradient =
                    normalized_road->second.ref_line.get_grad(s);
                const double hdg = std::atan2(gradient[1], gradient[0]);
                const double x = xyz[0];
                const double y = xyz[1];
                
                road_output.st_yaw[st_yaw_index].s = s;
                road_output.st_yaw[st_yaw_index].yaw = hdg;
                road_output.st_yaw[st_yaw_index].x = x;
                road_output.st_yaw[st_yaw_index].y = y;
                
                std::cout << "Road " << roadid << " - Geometry " << st_yaw_index 
                         << ": s=" << s << ", hdg=" << hdg 
                         << ", x=" << x << ", y=" << y << std::endl;
                
                ++st_yaw_index;
            }
            road_output.st_yaw_index = st_yaw_index;
        }
        
        XMLElement *lanes = road->FirstChildElement("lanes");
        if (!lanes) continue;

        for (auto& ref : sampling_lane_references[roadid])
            ref = SamplingLaneReference{};
        
        bool lane_capacity_reported = false;
        for (XMLElement *laneSection = lanes->FirstChildElement("laneSection"); laneSection; laneSection = laneSection->NextSiblingElement("laneSection")) {
            double lane_section_s = 0.0;
            if (laneSection->QueryDoubleAttribute("s", &lane_section_s) != XML_SUCCESS ||
                !std::isfinite(lane_section_s))
            {
                std::cerr << "Road " << roadid
                          << " contains a laneSection with an invalid s; section omitted"
                          << std::endl;
                continue;
            }

            const auto parse_lane_group = [&](XMLElement* lane_group) {
                if (!lane_group)
                    return;
                for (XMLElement* lane = lane_group->FirstChildElement("lane"); lane;
                     lane = lane->NextSiblingElement("lane"))
                {
                    const char* lane_id_text = lane->Attribute("id");
                    int laneid = 0;
                    if (!parse_strict_legacy_int(lane_id_text, laneid))
                    {
                        std::cerr << "Road " << roadid << ", laneSection "
                                  << lane_section_s << " has invalid lane id '"
                                  << (lane_id_text ? lane_id_text : "<missing>")
                                  << "'; lane omitted" << std::endl;
                        continue;
                    }
                    if (nums >= kLegacyLaneCapacity)
                    {
                        if (!lane_capacity_reported)
                        {
                            std::cerr << "Legacy lanenum capacity ("
                                      << kLegacyLaneCapacity << ") exceeded on road "
                                      << roadid << "; remaining lane sections are omitted"
                                      << std::endl;
                            lane_capacity_reported = true;
                        }
                        continue;
                    }

                    int encoded_lane_id = 0;
                    if (!encode_legacy_lane_id(roadid, laneid, 10, encoded_lane_id))
                    {
                        std::cerr << "Legacy lane id encoding overflow on road "
                                  << roadid << ", lane " << laneid << std::endl;
                        continue;
                    }

                    const int lane_storage_index = nums++;
                    lanenum[roadid][lane_storage_index] = laneid;
                    sampling_lane_references[roadid][lane_storage_index] =
                        SamplingLaneReference{true, lane_section_s, laneid};
                    int width_nums = 0;
                    bool width_capacity_reported = false;
                    for (XMLElement* widthElement = lane->FirstChildElement("width");
                         widthElement; widthElement = widthElement->NextSiblingElement("width"))
                    {
                        if (width_nums >= kLegacyWidthCapacity)
                        {
                            if (!width_capacity_reported)
                            {
                                std::cerr << "Legacy width coefficient capacity ("
                                          << kLegacyWidthCapacity << ") exceeded on road "
                                          << roadid << ", laneSection " << lane_section_s
                                          << ", lane " << laneid << std::endl;
                                width_capacity_reported = true;
                            }
                            continue;
                        }
                        Width& destination = width[roadid][lane_storage_index][width_nums];
                        destination.sOffset = widthElement->DoubleAttribute("sOffset");
                        destination.a = widthElement->DoubleAttribute("a");
                        destination.b = widthElement->DoubleAttribute("b");
                        destination.c = widthElement->DoubleAttribute("c");
                        destination.d = widthElement->DoubleAttribute("d");
                        width_nums++;
                    }

                    const auto destination_slot = road_slot->second.lane_slots.find(
                        std::make_pair(lane_section_s, laneid));
                    if (destination_slot == road_slot->second.lane_slots.end())
                        continue;
                    const int roadinfo_lane_index = destination_slot->second;
                    if (roadinfo_lane_index < 0 ||
                        roadinfo_lane_index >= kLegacyLaneCapacity)
                        continue;

                    bool lane_speed_assigned = false;
                    for (XMLElement* speedElement = lane->FirstChildElement("speed");
                         speedElement; speedElement = speedElement->NextSiblingElement("speed"))
                    {
                        double speed_kmh = 0.0;
                        if (parse_lane_speed_kmh(*speedElement, speed_kmh))
                        {
                            road_output.lane[roadinfo_lane_index].speed = speed_kmh;
                            lane_speed_assigned = true;
                            std::cout << "speed: " << speed_kmh << " km/h" << std::endl;
                            break;
                        }
                    }
                    if (!lane_speed_assigned && has_road_speed)
                        road_output.lane[roadinfo_lane_index].speed =
                            road_speed_kmh;

                    // The map lookup above is intentionally keyed by the raw
                    // lane id.  encoded_lane_id is checked only to guarantee
                    // that the legacy ID already stored by getlaneinfo was
                    // representable; comparing encoded and raw ids was the
                    // historical reason speed was never assigned for road > 0.
                    if (road_output.lane[roadinfo_lane_index].id != encoded_lane_id)
                    {
                        std::cerr << "RoadInfo lane mapping mismatch on road "
                                  << roadid << ", laneSection " << lane_section_s
                                  << ", lane " << laneid << std::endl;
                    }
                }
            };

            parse_lane_group(laneSection->FirstChildElement("left"));
            parse_lane_group(laneSection->FirstChildElement("right"));
        }
    }
}

/**
 * @brief 通过odr库解析车道详细信息
 * @details 使用OpenDriveMap（odr库）解析每条道路的车道信息，包括：
 *          1. 道路基本属性：ID、长度、类型
 *          2. 车道属性：ID（唯一化处理）、类型、宽度
 *          3. 车道标线属性：类型、颜色、宽高
 *          4. 交通设施：信号灯（动态信号）、标志牌（z>0）、地面标识（z=0）
 *          
 *          车道ID唯一化规则：lane.id = 原始laneId + roadId * 10
 *          标线ID唯一化规则：roadMark.id = 原始laneId + roadId * 20
 * @param filename OpenDRIVE文件路径
 * @return 本次请求的road/laneSection/lane到RoadInfo槽位映射
 */
LegacyRoadSlotMap getlaneinfo(const std::string& filename) {
    odr::OpenDriveMap odr_map(filename);
    LegacyRoadSlotMap road_slots;
    if (!odr_map.is_valid())
    {
        std::cerr << "Cannot build RoadInfo from invalid OpenDRIVE: "
                  << odr_map.get_parse_error() << std::endl;
        return road_slots;
    }

    // iterate roads
    int road_index = 0;

    for (odr::Road road: odr_map.get_roads()) {
        if (road_index >= kLegacyRoadInfoCapacity) {
            std::cerr << "Legacy RoadInfo capacity (" << kLegacyRoadInfoCapacity
                      << " roads) exceeded; remaining roads are omitted" << std::endl;
            break;
        }

        int road_id = -1;
        if (!parse_strict_legacy_int(road.id, road_id))
        {
            std::cerr << "Legacy RoadInfo cannot represent non-numeric road id '"
                      << road.id << "'; road omitted" << std::endl;
            continue;
        }
        if (road_id < 0 || road_id >= kLegacyRoadIdCapacity)
        {
            std::cerr << "Legacy array index cannot represent road id " << road_id
                      << "; road omitted" << std::endl;
            continue;
        }
        if (road_slots.find(road_id) != road_slots.end())
        {
            std::cerr << "Road ids '" << road.id
                      << "' and an earlier road collapse to the same legacy numeric id "
                      << road_id << "; later road omitted" << std::endl;
            continue;
        }

        roadinfo[road_index] = RoadInfo{};
        roadinfo[road_index].id = road_id;
        roadinfo[road_index].length = road.length;
        const auto road_type = road.s_to_type.begin();
        copy_fixed_string(roadinfo[road_index].type,
                          road_type == road.s_to_type.end() ? std::string{} : road_type->second);

        LegacyRoadSlot& current_road_slot = road_slots[road_id];
        current_road_slot.roadinfo_index = road_index;
        current_road_slot.source_road_id = road.id;
        int lane_index = 0;
        bool lane_capacity_reported = false;
        for (odr::LaneSection lanesection: road.get_lanesections()) {
            for (odr::Lane lanes: lanesection.get_lanes()) {
                if (lane_index >= kLegacyLaneCapacity) {
                    if (!lane_capacity_reported)
                    {
                        std::cerr << "Legacy RoadInfo lane capacity ("
                                  << kLegacyLaneCapacity << ") exceeded on road "
                                  << road.id << std::endl;
                        lane_capacity_reported = true;
                    }
                    break;
                }

                const char* lane_id_text = lanes.xml_node.attribute("id").as_string("");
                int raw_lane_id = 0;
                if (!parse_strict_legacy_int(lane_id_text, raw_lane_id) ||
                    raw_lane_id != lanes.id)
                {
                    std::cerr << "Road " << road.id << ", laneSection "
                              << lanesection.s0 << " has invalid lane id '"
                              << lane_id_text << "'; lane omitted" << std::endl;
                    continue;
                }

                int encoded_lane_id = 0;
                if (!encode_legacy_lane_id(road_id, raw_lane_id, 10, encoded_lane_id))
                {
                    std::cerr << "Legacy lane id encoding overflow on road "
                              << road.id << ", lane " << raw_lane_id << std::endl;
                    continue;
                }

                Lane& destination = roadinfo[road_index].lane[lane_index];
                destination.id = encoded_lane_id;
                copy_fixed_string(destination.type, lanes.type);
                store_legacy_lane_widths(road, lanesection, lanes, destination);

                for (odr::RoadMarkGroup roadmarkgroup: lanes.roadmark_groups) {
                    int encoded_roadmark_id = 0;
                    if (encode_legacy_lane_id(road_id, raw_lane_id, 20,
                                              encoded_roadmark_id))
                        destination.roadMark.id = encoded_roadmark_id;
                    copy_fixed_string(destination.roadMark.type, roadmarkgroup.type);
                    copy_fixed_string(destination.roadMark.color, roadmarkgroup.color);
                    destination.roadMark.width = roadmarkgroup.width;
                    destination.roadMark.height = roadmarkgroup.height;
                }

                current_road_slot.lane_slots.emplace(
                    std::make_pair(lanesection.s0, raw_lane_id), lane_index);
                lane_index++;
            }
            if (lane_index >= kLegacyLaneCapacity)
                break;
        }

        int TrafficLight_Num = 0;
        int TrafficSign_Num = 0;
        int TrafficObj_Num = 0;
        for (odr::RoadSignal signal: road.get_road_signals()) {
            const std::vector<int> applicable_lane_ids =
                get_legacy_signal_lane_ids(road, signal);
            if (signal.is_dynamic) {
                if (TrafficLight_Num >= 20) {
                    std::cerr << "Legacy traffic-light capacity exceeded on road " << road.id << std::endl;
                    continue;
                }
                int traffic_light_id = 0;
                if (!parse_strict_legacy_int(signal.id, traffic_light_id)) {
                    std::cerr << "Legacy traffic light cannot represent signal id '"
                              << signal.id << "'; signal omitted" << std::endl;
                    continue;
                }
                odr::Vec3D pt_xyz = road.get_xyz(signal.s0 /*s*/, signal.t0 /*t*/, signal.zOffset /*h*/);
                roadinfo[road_index].TrafficLight[TrafficLight_Num].gnss_position.x = pt_xyz[0];
                roadinfo[road_index].TrafficLight[TrafficLight_Num].gnss_position.y = pt_xyz[1];
                roadinfo[road_index].TrafficLight[TrafficLight_Num].gnss_position.z = pt_xyz[2];
                roadinfo[road_index].TrafficLight[TrafficLight_Num].traffic_light_id = traffic_light_id;
                for (std::size_t lane_id_index = 0;
                     lane_id_index < applicable_lane_ids.size() &&
                     lane_id_index < static_cast<std::size_t>(kLegacySignalLaneCapacity);
                     ++lane_id_index) {
                    roadinfo[road_index].TrafficLight[TrafficLight_Num]
                        .lane_id_tfc_light[lane_id_index] =
                        applicable_lane_ids[lane_id_index];
                }
                TrafficLight_Num++;
            } else {
                // zOffset is only the vertical placement of the signal. A
                // positive-height static signal is a sign; zero-height signal
                // geometry is retained by the legacy ground-marking bucket.
                if (signal.height > 0) {
                    if (TrafficSign_Num >= 20) {
                        std::cerr << "Legacy traffic-sign capacity exceeded on road " << road.id << std::endl;
                        continue;
                    }
                    int traffic_sign_id = 0;
                    int sign_type = 0;
                    if (!parse_strict_legacy_int(signal.id, traffic_sign_id) ||
                        !parse_strict_legacy_int(signal.subtype, sign_type)) {
                        std::cerr << "Legacy traffic sign cannot represent id/subtype '"
                                  << signal.id << "'/'" << signal.subtype
                                  << "'; signal omitted" << std::endl;
                        continue;
                    }
                    //printf("parse traffic sign success");
                    odr::Vec3D pt_xyz = road.get_xyz(signal.s0 /*s*/, signal.t0 /*t*/, signal.zOffset /*h*/);
                    roadinfo[road_index].TrafficSign[TrafficSign_Num].gnss_position.x = pt_xyz[0];
                    roadinfo[road_index].TrafficSign[TrafficSign_Num].gnss_position.y = pt_xyz[1];
                    roadinfo[road_index].TrafficSign[TrafficSign_Num].gnss_position.z = pt_xyz[2];
                    roadinfo[road_index].TrafficSign[TrafficSign_Num].traffic_sign_id = traffic_sign_id;
                    roadinfo[road_index].TrafficSign[TrafficSign_Num].sign_type = sign_type;
                    roadinfo[road_index].TrafficSign[TrafficSign_Num].sign_value = signal.value;
                    copy_fixed_string(roadinfo[road_index].TrafficSign[TrafficSign_Num].sign_unit, signal.unit);
                    for (std::size_t lane_id_index = 0;
                         lane_id_index < applicable_lane_ids.size() &&
                         lane_id_index < static_cast<std::size_t>(kLegacySignalLaneCapacity);
                         ++lane_id_index) {
                        roadinfo[road_index].TrafficSign[TrafficSign_Num]
                            .lane_id_tfc_sign[lane_id_index] =
                            applicable_lane_ids[lane_id_index];
                    }
                    TrafficSign_Num++;
                } else {
                    if (TrafficObj_Num >= 40) {
                        std::cerr << "Legacy ground-marking capacity exceeded on road " << road.id << std::endl;
                        continue;
                    }
                    int groundmarking_id = 0;
                    int groundmarking_type = 0;
                    if (!parse_strict_legacy_int(signal.id, groundmarking_id) ||
                        !parse_strict_legacy_int(signal.type, groundmarking_type)) {
                        std::cerr << "Legacy ground marking cannot represent id/type '"
                                  << signal.id << "'/'" << signal.type
                                  << "'; object omitted" << std::endl;
                        continue;
                    }
                    roadinfo[road_index].TrafficObj[TrafficObj_Num].groundmarking_id = groundmarking_id;
                    roadinfo[road_index].TrafficObj[TrafficObj_Num].sign_value = signal.value;
                    copy_fixed_string(roadinfo[road_index].TrafficObj[TrafficObj_Num].sign_unit, signal.unit);
                    roadinfo[road_index].TrafficObj[TrafficObj_Num].gdm_type = groundmarking_type;
                    odr::Vec3D pt_xyz = road.get_xyz(signal.s0 /*s*/, signal.t0 /*t*/, signal.zOffset /*h*/);
                    roadinfo[road_index].TrafficObj[TrafficObj_Num].points.x = pt_xyz[0];
                    roadinfo[road_index].TrafficObj[TrafficObj_Num].points.y = pt_xyz[1];
                    roadinfo[road_index].TrafficObj[TrafficObj_Num].points.z = pt_xyz[2];
                    for (std::size_t lane_id_index = 0;
                         lane_id_index < applicable_lane_ids.size() &&
                         lane_id_index < static_cast<std::size_t>(kLegacySignalLaneCapacity);
                         ++lane_id_index) {
                        roadinfo[road_index].TrafficObj[TrafficObj_Num]
                            .lane_id_groundmarking[lane_id_index] =
                            applicable_lane_ids[lane_id_index];
                    }
                    TrafficObj_Num++;
                }
            }
        }
        road_index++;
    }
    return road_slots;
}

// //参考线打点
// void parse_referenceline_point(const std::string& filename){
//     odr::OpenDriveMap odr_map(filename);
//     // iterate roads
//     for (odr::Road road: odr_map.get_roads()) {
//         int lane_index1 = stoi(road.id);
//         double s_referenceline = 0.0;//避免乱掉
//         double t_referenceline = 0;
//         int Point_index = 0;
//         int Reference_Line_index = 0;
//         int Point_num = 0;
//         odr::Road odr_road = odr_map.get_road(road.id);
//         for(int lane_index2 = 0;lane_index2<10;lane_index2++){
//             if(lanenum[lane_index1][lane_index2]==0){
//                 break;
//             }
//         }

//         /* 打点间隔计算，打100个点
//          * 若长度除以100后，距离大于2，按照实际间隔打点
//          * 若长度除以100后，距离小于2，按照2m间隔打点
//          */
//         double interval_dis = road.length/100; 
//         bool end_flag = false;
//         if(interval_dis<2){
//             interval_dis = 2;
//         }
//         Point_num = ceil(road.length / interval_dis);
//         Reference_Line_index = stoi(road.id);
//         for(int i = 0;i<Point_num;i++){
//             odr::Vec3D pt_xyz = odr_road.get_xyz(s_referenceline /*s*/, t_referenceline /*t*/, 0.0 /*h*/);
//             Reference_Line_ponit[Reference_Line_index][Point_index].x = pt_xyz[0];
//             Reference_Line_ponit[Reference_Line_index][Point_index].y = pt_xyz[1];
//             Reference_Line_ponit[Reference_Line_index][Point_index].z = pt_xyz[2];
//             Reference_Line_ponit[Reference_Line_index][Point_index].s = s_referenceline;
//             Reference_Line_ponit[Reference_Line_index][Point_index].t = t_referenceline;
//             Point_index++;
//             s_referenceline = s_referenceline+interval_dis;
//             if(road.length-s_referenceline<interval_dis){
//                 end_flag = true;
//                 s_referenceline = road.length;
//                 break;
//             }
//         }
//         if(end_flag){
//             odr::Vec3D pt_xyz = odr_road.get_xyz(s_referenceline /*s*/, 0 /*t*/, 0.0 /*h*/);
//             Reference_Line_ponit[Reference_Line_index][Point_index].roadid = Reference_Line_index;
//             Reference_Line_ponit[Reference_Line_index][Point_index].x = pt_xyz[0];
//             Reference_Line_ponit[Reference_Line_index][Point_index].y = pt_xyz[1];
//             Reference_Line_ponit[Reference_Line_index][Point_index].z = pt_xyz[2];
//             Reference_Line_ponit[Reference_Line_index][Point_index].s = s_referenceline;
//             Reference_Line_ponit[Reference_Line_index][Point_index].t = t_referenceline;
//         }
//         //std::cout << "Parsing road ID: " << road.id << std::endl;
//         // std::cout << "Parsing road Length: " << road.length << std::endl;
//         // std::cout << "Point_num: " << Point_num << std::endl;
//         // for(int Point_index = 0;Point_index<Point_num;Point_index++){
//         //     std::cout << "Reference_Line_ponit.x:" << Reference_Line_ponit[Reference_Line_index][Point_index].x << std::endl;
//         //     std::cout << "Reference_Line_ponit.y:" << Reference_Line_ponit[Reference_Line_index][Point_index].y << std::endl;
//         //     std::cout << "Reference_Line_ponit.z:" << Reference_Line_ponit[Reference_Line_index][Point_index].z << std::endl;
//         // }
//     }
// }
namespace {
bool parse_sampling_road_index(const std::string& road_id, int& road_index);
}

/**
 * @brief 参考线几何采样点生成
 * @details 在每条道路的参考线上生成采样点，采样策略：
 *          - 根据roadinfo中的st_yaw几何变化点数据进行打点
 *          - 在每个几何变化点位置记录xyz坐标和st坐标
 *          - 最后一个点固定为道路终点（s = road.length）
 *          结果存入 Reference_Line_ponit[roadId][pointIndex]
 * @param filename OpenDRIVE文件路径
 */
void parse_referenceline_point(const std::string& filename){
    odr::OpenDriveMap odr_map(filename);
    constexpr int reference_point_capacity =
            static_cast<int>(sizeof(Reference_Line_ponit[0]) / sizeof(Reference_Line_ponit[0][0]));
    static_assert(reference_point_capacity > 0, "reference-line point storage must not be empty");
    // iterate roads
    for (odr::Road road: odr_map.get_roads()) {
        int reference_line_index = -1;
        if (!parse_sampling_road_index(road.id, reference_line_index)) {
            std::cerr << "Legacy reference-line array cannot represent road id '" << road.id << "'" << std::endl;
            continue;
        }
        std::set<double> positions;
        std::string sampling_error;
        if (!get_legacy_reference_line_positions(road, &positions,
                                                 &sampling_error))
        {
            std::cerr << "Legacy reference line omitted: " << sampling_error
                      << std::endl;
            continue;
        }

        std::memset(Reference_Line_ponit[reference_line_index], 0,
                    sizeof(Reference_Line_ponit[reference_line_index]));
        int point_index = 0;
        for (const double s : positions)
        {
            if (point_index >= reference_point_capacity)
                break; // preflight and helper already reject this condition
            const odr::Vec3D xyz = road.ref_line.get_xyz(s);
            Ponit_3D& point =
                Reference_Line_ponit[reference_line_index][point_index++];
            point.roadid = reference_line_index;
            point.x = xyz[0];
            point.y = xyz[1];
            point.z = xyz[2];
            point.s = s;
            point.t = 0.0;
        }
    }
}

namespace {

bool parse_sampling_road_index(const std::string& road_id, int& road_index)
{
    try {
        std::size_t consumed = 0;
        const long long parsed = std::stoll(road_id, &consumed, 10);
        if (consumed != road_id.size() || parsed < 0 || parsed >= kSamplingRoadCapacity) {
            return false;
        }
        road_index = static_cast<int>(parsed);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool sampling_lane_slot(const int lane_id, int& lane_slot)
{
    if (lane_id == 0) {
        lane_slot = 0;
        return true;
    }
    if (lane_id > 0 && lane_id < kSamplingLaneCapacity) {
        lane_slot = lane_id;
        return true;
    }
    if (lane_id < 0 && lane_id > -kSamplingLaneCapacity) {
        lane_slot = kSamplingLaneCapacity + lane_id;
        return true;
    }
    return false;
}

bool sampling_border_side(const int lane_id, int& side_index)
{
    if (lane_id > 0) {
        side_index = 0;
        return true;
    }
    if (lane_id < 0) {
        side_index = 1;
        return true;
    }
    return false;
}

bool append_logic_boundary_point(const odr::Road& road,
                                 const int road_index,
                                 const int lane_slot,
                                 int& point_index,
                                 const double s,
                                 const double t,
                                 bool& capacity_reported)
{
    if (road_index < 0 || road_index >= kSamplingRoadCapacity ||
        lane_slot < 0 || lane_slot >= kSamplingLaneCapacity ||
        point_index < 0 || point_index >= kLogicPointCapacity) {
        if (!capacity_reported) {
            std::cerr << "Legacy logical-boundary capacity exceeded for road " << road.id
                      << ", lane slot " << lane_slot << "; remaining points are omitted" << std::endl;
            capacity_reported = true;
        }
        return false;
    }

    Ponit_3D& point = Logic_Boundary_Point[road_index][lane_slot][point_index];
    point.roadid = road_index;
    point.s = s;
    point.t = t;
    const odr::Vec3D pt_xyz = road.get_surface_pt(s, t);
    point.x = pt_xyz[0];
    point.y = pt_xyz[1];
    point.z = pt_xyz[2];
    ++point_index;
    return true;
}

struct SamplingLaneView
{
    const odr::LaneSection* section = nullptr;
    const odr::Lane* lane = nullptr;
    double section_start = 0.0;
    double section_end = 0.0;
};

bool resolve_sampling_lane(const odr::Road& road,
                           const int road_index,
                           const int lane_storage_index,
                           SamplingLaneView& view)
{
    view = SamplingLaneView{};
    if (road_index < 0 || road_index >= kSamplingRoadCapacity ||
        lane_storage_index < 0 || lane_storage_index >= kSamplingLaneCapacity)
        return false;

    const SamplingLaneReference& reference =
        sampling_lane_references[road_index][lane_storage_index];
    if (!reference.valid ||
        reference.lane_id != lanenum[road_index][lane_storage_index])
        return false;

    const auto section = road.s_to_lanesection.find(reference.lane_section_s0);
    if (section == road.s_to_lanesection.end())
        return false;
    const auto lane = section->second.id_to_lane.find(reference.lane_id);
    if (lane == section->second.id_to_lane.end())
        return false;

    const double section_end = road.get_lanesection_end(section->second);
    if (!std::isfinite(section->second.s0) || !std::isfinite(section_end) ||
        section_end < section->second.s0)
        return false;

    view.section = &section->second;
    view.lane = &lane->second;
    view.section_start = section->second.s0;
    view.section_end = section_end;
    return true;
}

double sampling_lane_outer_t(const SamplingLaneView& view, const double s)
{
    if (!view.lane || !std::isfinite(s) || s < view.section_start ||
        s > view.section_end)
        return std::numeric_limits<double>::quiet_NaN();
    return view.lane->outer_border.get(s);
}

void store_dense_sampling_point(const odr::Road& road,
                                Ponit_3D (&points)[kDensePointCapacity],
                                const int road_index,
                                const int destination_index,
                                const double s,
                                const double t)
{
    Ponit_3D& point = points[destination_index];
    point.roadid = road_index;
    point.s = s;
    point.t = t;
    const odr::Vec3D xyz = road.get_surface_pt(s, t);
    point.x = xyz[0];
    point.y = xyz[1];
    point.z = xyz[2];
}

void sample_dense_lane_boundaries(
    const std::string& filename,
    Ponit_3D (&destination)[kSamplingRoadCapacity][kSamplingLaneCapacity]
                           [kDensePointCapacity],
    const char* label,
    const DenseLaneSamplingMode mode)
{
    odr::OpenDriveMap map(filename);
    for (const odr::Road& road : map.get_roads())
    {
        int road_index = -1;
        if (!parse_sampling_road_index(road.id, road_index))
        {
            std::cerr << "Legacy " << label << " arrays cannot represent road id '"
                      << road.id << "'" << std::endl;
            continue;
        }

        int point_counts[kSamplingLaneCapacity]{};
        bool initialized[kSamplingLaneCapacity]{};

        for (int lane_storage_index = 0;
             lane_storage_index < kSamplingLaneCapacity;
             ++lane_storage_index)
        {
            SamplingLaneView view;
            if (!resolve_sampling_lane(road, road_index, lane_storage_index, view))
                continue;

            int lane_slot = -1;
            if (!sampling_lane_slot(view.lane->id, lane_slot))
            {
                std::cerr << "Legacy " << label << " capacity cannot represent lane "
                          << view.lane->id << " on road " << road.id << std::endl;
                continue;
            }
            if (!initialized[lane_slot])
            {
                std::memset(destination[road_index][lane_slot], 0,
                            sizeof(destination[road_index][lane_slot]));
                initialized[lane_slot] = true;
            }

            std::set<double> positions;
            std::string sampling_error;
            if (!get_legacy_lane_sampling_positions(
                    road, *view.section, *view.lane, mode, &positions,
                    &sampling_error))
            {
                std::cerr << "Legacy " << label << " samples omitted: "
                          << sampling_error << std::endl;
                continue;
            }
            std::size_t additional_points = positions.size();
            if (point_counts[lane_slot] > 0 && !positions.empty() &&
                std::abs(destination[road_index][lane_slot]
                                        [point_counts[lane_slot] - 1]
                                            .s -
                         *positions.begin()) < 1e-9)
                --additional_points;
            if (static_cast<std::size_t>(point_counts[lane_slot]) +
                    additional_points >
                static_cast<std::size_t>(kDensePointCapacity))
            {
                std::cerr << "Legacy " << label << " point capacity exceeded on road "
                          << road.id << ", lane " << view.lane->id
                          << "; the lane is omitted instead of truncated"
                          << std::endl;
                std::memset(destination[road_index][lane_slot], 0,
                            sizeof(destination[road_index][lane_slot]));
                point_counts[lane_slot] = 0;
                continue;
            }

            for (const double s : positions)
            {
                const double outer_t = sampling_lane_outer_t(view, s);
                double t = outer_t;
                if (mode == DenseLaneSamplingMode::LaneCenter && view.lane->id != 0)
                {
                    const int inner_lane_id =
                        view.lane->id > 0 ? view.lane->id - 1 : view.lane->id + 1;
                    const auto inner_lane = view.section->id_to_lane.find(inner_lane_id);
                    if (inner_lane == view.section->id_to_lane.end())
                    {
                        std::cerr << "Lane " << view.lane->id << " on road "
                                  << road.id << ", laneSection " << view.section_start
                                  << " has no inner neighbour; center samples omitted"
                                  << std::endl;
                        break;
                    }
                    const double inner_t = inner_lane->second.outer_border.get(s);
                    t = (inner_t + outer_t) * 0.5;
                }
                if (!std::isfinite(t))
                    continue;

                int& point_count = point_counts[lane_slot];
                if (point_count > 0 &&
                    std::abs(destination[road_index][lane_slot][point_count - 1].s - s) < 1e-9)
                {
                    // At a laneSection boundary prefer the new section's
                    // geometry in case its width changes discontinuously.
                    store_dense_sampling_point(road,
                                               destination[road_index][lane_slot],
                                               road_index,
                                               point_count - 1,
                                               s,
                                               t);
                    continue;
                }

                store_dense_sampling_point(road,
                                           destination[road_index][lane_slot],
                                           road_index,
                                           point_count,
                                           s,
                                           t);
                ++point_count;
            }
        }
    }
}

} // namespace

/**
 * @brief 车道标线（RoadMark）几何采样点生成
 * @details 在每条车道的边界线位置按几何误差自适应采样：
 *          - 保留车道段端点、参考线曲率及宽度变化关键点
 *          - 输出点使用完整路面模型（高程、超高、横坡和车道高度）
 *          - 参考线位置使用同一有界自适应采样策略
 *          结果存入 RoadMark_ponit[roadId][markId][pointIndex]
 * @param filename OpenDRIVE文件路径
 */
void parse_roadmark_point(const std::string& filename)
{
    sample_dense_lane_boundaries(filename, RoadMark_ponit, "road-mark",
                                 DenseLaneSamplingMode::OuterBoundary);

    // Slot zero is reserved by the legacy ABI for the road reference line.
    // Build it from the same bounded adaptive sample set; a raw memcpy of the
    // first 100 entries could omit the endpoint of a 101..300 point reference.
    odr::OpenDriveMap map(filename);
    for (const odr::Road& road : map.get_roads())
    {
        int road_index = -1;
        if (!parse_sampling_road_index(road.id, road_index))
            continue;
        std::set<double> positions;
        std::string sampling_error;
        if (!get_legacy_reference_line_positions(road, &positions,
                                                 &sampling_error) ||
            positions.size() >
                static_cast<std::size_t>(kDensePointCapacity))
        {
            std::cerr << "Legacy road-mark reference slot omitted on road "
                      << road.id << ": " << sampling_error << std::endl;
            continue;
        }
        std::memset(RoadMark_ponit[road_index][0], 0,
                    sizeof(RoadMark_ponit[road_index][0]));
        int point_index = 0;
        for (const double s : positions)
            store_dense_sampling_point(road,
                                       RoadMark_ponit[road_index][0],
                                       road_index, point_index++, s, 0.0);
    }
}

/**
 * @brief 逻辑边界点生成（车道宽度变化关键点）
 * @details 生成车道边界的逻辑关键点，用于精确表达车道宽度变化。
 *          与parse_roadmark_point的密集均匀采样不同，本函数只在关键位置生成点：
 * 
 *          【有宽度变化的车道】（width_num > 1）分段处理：
 *          - 恒定宽度段（b=c=d=0）：只在起止点和道路几何变化点打点
 *          - 渐变段（<20m）：在起止点和几何变化点打点
 *          - 渐变段（>=20m）：每10m一个点，加上几何变化点
 * 
 *          【无宽度变化的车道】（width_num = 1）：
 *          - 在每个几何变化点打点，首尾补充起终点
 *          - 若无几何变化点，则只打起终两个点
 * 
 *          结果存入 Logic_Boundary_Point[roadId][laneIndex][pointIndex]
 * @param filename OpenDRIVE文件路径
 */
void parse_logical_roadmark_point(const std::string& filename)
{
    odr::OpenDriveMap map(filename);
    for (const odr::Road& road : map.get_roads())
    {
        int road_index = -1;
        if (!parse_sampling_road_index(road.id, road_index))
        {
            std::cerr << "Legacy logical-boundary arrays cannot represent road id '"
                      << road.id << "'" << std::endl;
            continue;
        }

        int point_counts[kSamplingLaneCapacity]{};
        bool initialized[kSamplingLaneCapacity]{};
        bool capacity_reported[kSamplingLaneCapacity]{};
        for (int lane_storage_index = 0;
             lane_storage_index < kSamplingLaneCapacity;
             ++lane_storage_index)
        {
            SamplingLaneView view;
            if (!resolve_sampling_lane(road, road_index, lane_storage_index, view))
                continue;

            int lane_slot = -1;
            if (!sampling_lane_slot(view.lane->id, lane_slot))
            {
                std::cerr << "Legacy logical-boundary capacity cannot represent lane "
                          << view.lane->id << " on road " << road.id << std::endl;
                continue;
            }
            if (!initialized[lane_slot])
            {
                std::memset(Logic_Boundary_Point[road_index][lane_slot], 0,
                            sizeof(Logic_Boundary_Point[road_index][lane_slot]));
                initialized[lane_slot] = true;
            }

            // outer_border already contains every inner-lane contribution.
            // Adaptive sampling therefore retains reference curvature and all
            // cumulative inner width breakpoints, which the former
            // current-lane-only width scan could miss.
            std::set<double> positions;
            std::string sampling_error;
            if (!get_legacy_lane_sampling_positions(
                    road, *view.section, *view.lane,
                    DenseLaneSamplingMode::OuterBoundary, &positions,
                    &sampling_error))
            {
                std::cerr << "Legacy logical-boundary samples omitted: "
                          << sampling_error << std::endl;
                continue;
            }
            std::size_t additional_points = positions.size();
            if (point_counts[lane_slot] > 0 && !positions.empty() &&
                std::abs(Logic_Boundary_Point[road_index][lane_slot]
                                                [point_counts[lane_slot] - 1]
                                                    .s -
                         *positions.begin()) < 1e-9)
                --additional_points;
            if (static_cast<std::size_t>(point_counts[lane_slot]) +
                    additional_points >
                static_cast<std::size_t>(kLogicPointCapacity))
            {
                std::cerr << "Legacy logical-boundary capacity exceeded on road "
                          << road.id << ", lane " << view.lane->id
                          << "; the boundary is omitted instead of truncated"
                          << std::endl;
                std::memset(Logic_Boundary_Point[road_index][lane_slot], 0,
                            sizeof(Logic_Boundary_Point[road_index][lane_slot]));
                point_counts[lane_slot] = 0;
                continue;
            }

            for (const double s : positions)
            {
                const double t = sampling_lane_outer_t(view, s);
                if (!std::isfinite(t))
                    continue;

                int& point_count = point_counts[lane_slot];
                if (point_count > 0 &&
                    std::abs(Logic_Boundary_Point[road_index][lane_slot]
                                                     [point_count - 1]
                                                         .s -
                             s) < 1e-9)
                {
                    // Keep one copy of a shared laneSection boundary and use
                    // the new section's t value at a discontinuity.
                    --point_count;
                }
                append_logic_boundary_point(road,
                                            road_index,
                                            lane_slot,
                                            point_count,
                                            s,
                                            t,
                                            capacity_reported[lane_slot]);
            }
        }
    }
}


/**
 * @brief 车道中心线几何采样点生成
 * @details 在每条车道中心按几何误差自适应采样；输出点包含高程、
 *          超高、横坡和车道高度。超过固定容量时整条车道拒绝输出，
 *          不进行静默截断。
 *          结果存入 Lane_ponit[roadId][laneIndex][pointIndex]
 * @param filename OpenDRIVE文件路径
 */
void parse_lane_point(const std::string& filename)
{
    sample_dense_lane_boundaries(filename, Lane_ponit, "lane",
                                 DenseLaneSamplingMode::LaneCenter);
    printRoadMarkAndLanePoints();
}

/**
 * @brief 道路边界线采样点生成
 * @details 为类型为"border"的车道生成边界采样点。
 *          边界无实际宽度，采样位置为最外侧行车道边界向外偏移1.5m处。
 *          正数车道ID方向偏移+1.5m，负数车道ID方向偏移-1.5m。
 *          结果存入 Border_ponit[roadId][sideIndex][pointIndex]
 * @param filename OpenDRIVE文件路径
 */
void parse_border_point(const std::string& filename)
{
    odr::OpenDriveMap map(filename);
    for (const odr::Road& road : map.get_roads())
    {
        int road_index = -1;
        if (!parse_sampling_road_index(road.id, road_index))
        {
            std::cerr << "Legacy border arrays cannot represent road id '"
                      << road.id << "'" << std::endl;
            continue;
        }

        int point_counts[2]{};
        bool initialized[2]{};
        for (int lane_storage_index = 0;
             lane_storage_index < kSamplingLaneCapacity;
             ++lane_storage_index)
        {
            SamplingLaneView view;
            if (!resolve_sampling_lane(road, road_index, lane_storage_index, view) ||
                view.lane->type != "border")
                continue;

            int side_index = -1;
            if (!sampling_border_side(view.lane->id, side_index))
                continue;
            if (!initialized[side_index])
            {
                std::memset(Border_ponit[road_index][side_index], 0,
                            sizeof(Border_ponit[road_index][side_index]));
                initialized[side_index] = true;
            }

            const int inner_lane_id =
                view.lane->id > 0 ? view.lane->id - 1 : view.lane->id + 1;
            const auto inner_lane = view.section->id_to_lane.find(inner_lane_id);
            if (inner_lane == view.section->id_to_lane.end())
            {
                std::cerr << "Border lane " << view.lane->id << " on road "
                          << road.id << ", laneSection " << view.section_start
                          << " has no inner neighbour; border samples omitted"
                          << std::endl;
                continue;
            }

            std::set<double> positions;
            std::string sampling_error;
            if (!get_legacy_lane_sampling_positions(
                    road, *view.section, inner_lane->second,
                    DenseLaneSamplingMode::OuterBoundary, &positions,
                    &sampling_error))
            {
                std::cerr << "Legacy border samples omitted: "
                          << sampling_error << std::endl;
                continue;
            }
            std::size_t additional_points = positions.size();
            if (point_counts[side_index] > 0 && !positions.empty() &&
                std::abs(Border_ponit[road_index][side_index]
                                        [point_counts[side_index] - 1]
                                            .s -
                         *positions.begin()) < 1e-9)
                --additional_points;
            if (static_cast<std::size_t>(point_counts[side_index]) +
                    additional_points >
                static_cast<std::size_t>(kDensePointCapacity))
            {
                std::cerr << "Legacy border point capacity exceeded on road "
                          << road.id
                          << "; the side is omitted instead of truncated"
                          << std::endl;
                std::memset(Border_ponit[road_index][side_index], 0,
                            sizeof(Border_ponit[road_index][side_index]));
                point_counts[side_index] = 0;
                continue;
            }

            for (const double s : positions)
            {
                const double inner_t = inner_lane->second.outer_border.get(s);
                const double t = inner_t + (view.lane->id > 0 ? 1.5 : -1.5);
                if (!std::isfinite(t))
                    continue;

                int& point_count = point_counts[side_index];
                if (point_count > 0 &&
                    std::abs(Border_ponit[road_index][side_index]
                                                 [point_count - 1]
                                                     .s -
                             s) < 1e-9)
                {
                    store_dense_sampling_point(road,
                                               Border_ponit[road_index][side_index],
                                               road_index,
                                               point_count - 1,
                                               s,
                                               t);
                    continue;
                }

                store_dense_sampling_point(road,
                                           Border_ponit[road_index][side_index],
                                           road_index,
                                           point_count,
                                           s,
                                           t);
                ++point_count;
            }
        }
    }
}

bool populate_legacy_topology(const odr::OpenDriveMap& map,
                              std::string* error)
{
    std::vector<newmap::legacy::LaneRelation> successors;
    std::vector<newmap::legacy::LaneRelation> predecessors;
    if (!newmap::legacy::BuildReferenceLineRelations(map, &successors,
                                                      error) ||
        !newmap::legacy::InvertRelations(successors, &predecessors, error))
        return false;
    std::memset(successor_id, 0, sizeof(successor_id));
    std::memset(predecessor_id, 0, sizeof(predecessor_id));
    return newmap::legacy::StoreRelations(
               successors, successor_id, "successor", error) &&
           newmap::legacy::StoreRelations(
               predecessors, predecessor_id, "predecessor", error);
}

/**
 * @brief 计算二维平面上两点间的欧几里得距离
 */
double calcDistance(const Point& p1, const Point& p2) {
    return sqrt(pow(p2.x - p1.x, 2) + pow(p2.y - p1.y, 2));
}

// OpenDRIVE文件所在的基础路径（VTD仿真环境的默认项目路径）
const std::string BASE_PATH = R"(/home/lenovo/VIRES/VTD.2024.2/Runtime/Tools/ROD/DefaultProject/Odr/)";

void reset_legacy_output_state()
{
    // These are persistent process globals because the legacy ABI is a set of
    // fixed arrays. A complete reset is required before every request; clearing
    // only the shared segment would re-copy stale producer-side entries.
    std::memset(lanenum, 0, sizeof(lanenum));
    for (auto& row : sampling_lane_references)
        for (auto& ref : row)
            ref = SamplingLaneReference{};
    std::memset(successor_id, 0, sizeof(successor_id));
    std::memset(predecessor_id, 0, sizeof(predecessor_id));
    std::memset(Reference_Line_ponit, 0, sizeof(Reference_Line_ponit));
    std::memset(RoadMark_ponit, 0, sizeof(RoadMark_ponit));
    std::memset(Lane_ponit, 0, sizeof(Lane_ponit));
    std::memset(Border_ponit, 0, sizeof(Border_ponit));
    std::memset(Logic_Boundary_Point, 0, sizeof(Logic_Boundary_Point));
    std::memset(width, 0, sizeof(width));
    std::memset(roadinfo, 0, sizeof(roadinfo));
    myMap.clear();
    startST_global = STCoordinate{};
    goalST_global = STCoordinate{};
}

class XodrFileSnapshot
{
public:
    explicit XodrFileSnapshot(const std::string& source_path)
    {
        Create(source_path);
    }

    ~XodrFileSnapshot()
    {
        if (!path_.empty())
            unlink(path_.c_str());
    }

    XodrFileSnapshot(const XodrFileSnapshot&) = delete;
    XodrFileSnapshot& operator=(const XodrFileSnapshot&) = delete;

    bool valid() const { return !path_.empty(); }
    const std::string& path() const { return path_; }
    const std::string& error() const { return error_; }

private:
    static bool SameSourceState(const struct stat& before,
                                const struct stat& after)
    {
        if (before.st_dev != after.st_dev || before.st_ino != after.st_ino ||
            before.st_size != after.st_size ||
            before.st_mtime != after.st_mtime ||
            before.st_ctime != after.st_ctime)
            return false;
#if defined(__APPLE__)
        return before.st_mtimespec.tv_nsec == after.st_mtimespec.tv_nsec &&
               before.st_ctimespec.tv_nsec == after.st_ctimespec.tv_nsec;
#elif defined(__linux__)
        return before.st_mtim.tv_nsec == after.st_mtim.tv_nsec &&
               before.st_ctim.tv_nsec == after.st_ctim.tv_nsec;
#else
        return true;
#endif
    }

    void Create(const std::string& source_path)
    {
        int open_flags = O_RDONLY;
#ifdef O_CLOEXEC
        open_flags |= O_CLOEXEC;
#endif
#ifdef O_NOFOLLOW
        open_flags |= O_NOFOLLOW;
#endif
        const int source_fd = open(source_path.c_str(), open_flags);
        if (source_fd < 0)
        {
            error_ = "cannot open source OpenDRIVE: " +
                     std::string(std::strerror(errno));
            return;
        }

        struct stat before{};
        if (fstat(source_fd, &before) != 0 || !S_ISREG(before.st_mode))
        {
            error_ = "source OpenDRIVE is not a readable regular file";
            close(source_fd);
            return;
        }
        constexpr std::uint64_t kMaximumSnapshotBytes =
            UINT64_C(512) * 1024U * 1024U;
        if (before.st_size < 0 ||
            static_cast<std::uint64_t>(before.st_size) >
                kMaximumSnapshotBytes)
        {
            error_ = "source OpenDRIVE exceeds the 512 MiB request limit";
            close(source_fd);
            return;
        }

        char temporary_path[] = "/tmp/newmap-xodr-XXXXXX";
        const int snapshot_fd = mkstemp(temporary_path);
        if (snapshot_fd < 0)
        {
            error_ = "cannot create private OpenDRIVE snapshot: " +
                     std::string(std::strerror(errno));
            close(source_fd);
            return;
        }
        (void)fchmod(snapshot_fd, 0600);

        bool copied = true;
        std::uint64_t copied_bytes = 0;
        char buffer[64 * 1024];
        for (;;)
        {
            ssize_t read_count = read(source_fd, buffer, sizeof(buffer));
            if (read_count < 0 && errno == EINTR)
                continue;
            if (read_count < 0)
            {
                error_ = "cannot read source OpenDRIVE: " +
                         std::string(std::strerror(errno));
                copied = false;
                break;
            }
            if (read_count == 0)
                break;
            if (static_cast<std::uint64_t>(read_count) >
                kMaximumSnapshotBytes - copied_bytes)
            {
                error_ = "source OpenDRIVE grew beyond the 512 MiB request limit while being snapshotted";
                copied = false;
                break;
            }
            copied_bytes += static_cast<std::uint64_t>(read_count);

            ssize_t written = 0;
            while (written < read_count)
            {
                const ssize_t write_count =
                    write(snapshot_fd, buffer + written,
                          static_cast<std::size_t>(read_count - written));
                if (write_count < 0 && errno == EINTR)
                    continue;
                if (write_count <= 0)
                {
                    error_ = "cannot write private OpenDRIVE snapshot: " +
                             std::string(std::strerror(errno));
                    copied = false;
                    break;
                }
                written += write_count;
            }
            if (!copied)
                break;
        }

        struct stat after{};
        if (copied &&
            (fstat(source_fd, &after) != 0 ||
             !SameSourceState(before, after)))
        {
            error_ = "source OpenDRIVE changed while it was being snapshotted; retry the request";
            copied = false;
        }

        if (close(source_fd) != 0 && copied)
        {
            error_ = "cannot close source OpenDRIVE after snapshot";
            copied = false;
        }
        if (close(snapshot_fd) != 0 && copied)
        {
            error_ = "cannot close private OpenDRIVE snapshot";
            copied = false;
        }
        if (!copied)
        {
            unlink(temporary_path);
            return;
        }
        path_ = temporary_path;
    }

    std::string path_;
    std::string error_;
};

/**
 * @brief UDP数据接收线程函数
 * @details 在8080端口持续监听UDP数据包，接收包含地图文件名和起终点坐标的请求。
 *          接收到数据后：
 *          1. 解析xodr结构体数据
 *          2. 拼接完整文件路径（BASE_PATH + filename）
 *          3. 将完整请求放入有界队列
 *          4. 通过条件变量通知主线程处理
 */
void receive_xodr_data()
{
    #define PORT 8080
    #define BUFFER_SIZE 1024
    // 创建UDP socket
    int sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd < 0)
    {
        std::cerr << "Failed to create socket: " << strerror(errno) << std::endl;
        request_queue.Close();
        return;
    }

    // 配置服务器地址结构
    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(PORT);

    // 绑定socket到指定端口
    if (::bind(sock_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
    {
        std::cerr << "Bind failed: " << strerror(errno) << std::endl;
        close(sock_fd);
        request_queue.Close();
        return;
    }

    // 接收数据
    struct sockaddr_in client_addr;
    socklen_t client_len = sizeof(client_addr);
    char buffer[BUFFER_SIZE];

    std::cout << "Waiting for data on port " << PORT << "..." << std::endl;

    while(true) // 保持接收进程一直在线
    {
        ssize_t received_bytes = recvfrom(sock_fd, buffer, BUFFER_SIZE-1, 0,
                                          (struct sockaddr *)&client_addr, &client_len);

        if (received_bytes < 0)
        {
            std::cerr << "Failed to receive data: " << strerror(errno) << std::endl;
            continue; // 继续等待下一个数据
        }

        if (received_bytes != static_cast<ssize_t>(sizeof(xodr)))
        {
            std::cerr << "Rejected UDP request with " << received_bytes
                      << " bytes; expected exactly " << sizeof(xodr) << std::endl;
            continue;
        }

        // 数据包长度已经验证，可以安全复制到固定协议结构体。
        xodr temp_data{};
        memcpy(&temp_data, buffer, sizeof(xodr));
        
        // 确保文件名以null结尾
        temp_data.filename[sizeof(temp_data.filename) - 1] = '\0';

        if (!std::isfinite(temp_data.start_x) || !std::isfinite(temp_data.start_y) ||
            !std::isfinite(temp_data.end_x) || !std::isfinite(temp_data.end_y))
        {
            std::cerr << "Rejected UDP request containing non-finite coordinates" << std::endl;
            continue;
        }
        
        const std::string filename(temp_data.filename);
        if (!newmap::app::IsSafeXodrFilename(filename))
        {
            std::cerr << "Rejected unsafe or non-xodr filename: " << filename << std::endl;
            continue;
        }

        // 构造完整路径
        const std::string full_path = BASE_PATH + filename;
        
        // 检查路径长度是否合法
        if (full_path.length() >= sizeof(temp_data.filename))
        {
            std::cerr << "Path too long! Max allowed: "
                      << sizeof(temp_data.filename) - 1
                      << " characters" << std::endl;
            continue; // 继续等待下一个数据
        }

        xodr request{};
        copy_fixed_string(request.filename, full_path);
        request.start_x = temp_data.start_x;
        request.start_y = temp_data.start_y;
        request.end_x = temp_data.end_x;
        request.end_y = temp_data.end_y;

        if (!request_queue.TryPush(request))
        {
            std::cerr << "Request queue is full; dropped " << filename << std::endl;
            continue;
        }

        std::cout << "Received filename: " << request.filename << std::endl;
        std::cout << "Coordinates: start(" << request.start_x << ", " << request.start_y
                  << "), end(" << request.end_x << ", " << request.end_y << ")" << std::endl;
        std::cout << "From IP: " << inet_ntoa(client_addr.sin_addr)
                  << ", Port: " << ntohs(client_addr.sin_port) << std::endl;
    }
    
    // 关闭socket
    close(sock_fd);
}

void copy_sparse_topology_to_roadinfo(const LegacyRoadSlotMap& road_slots)
{
    // Transpose only explicitly mapped slots. Scanning the complete legacy
    // topology arrays costs billions of comparisons and makes ID 0 unusable as
    // soon as zero is treated as an empty-slot sentinel.
    for (const auto& road_entry : road_slots) {
        const int road_id = road_entry.first;
        const int roadinfo_index = road_entry.second.roadinfo_index;
        if (road_id < 0 || road_id >= 1024 || roadinfo_index < 0 || roadinfo_index >= 100)
            continue;
        for (const auto& lane_entry : road_entry.second.lane_slots) {
            const int lane_index = lane_entry.second;
            if (lane_index < 0 || lane_index >= 20)
                continue;
            const int lane_key = roadinfo[roadinfo_index].lane[lane_index].id;
            if (lane_key < 0 || lane_key >= 10240)
                continue;
            for (int relation_index = 0; relation_index < 10; ++relation_index) {
                roadinfo[roadinfo_index].lane[lane_index].successor[relation_index].elementId =
                    successor_id[road_id][lane_key][relation_index];
                roadinfo[roadinfo_index].lane[lane_index].predecessor[relation_index].elementId =
                    predecessor_id[road_id][lane_key][relation_index];
            }
        }
    }
}

/**
 * @brief 主函数 - 程序入口
 * @details 程序运行流程：
 *          1. 启动UDP数据接收线程（端口8080），持续监听地图请求
 *          2. 主线程进入事件循环，等待条件变量通知
 *          3. 收到新请求后，按以下顺序处理：
 *             a. 解析车道信息（getlaneinfo）和XML补充信息（getxmlinfo）
 *             b. 由公共结构化拓扑生成道路连接关系
 *             c. 经过容量检查后生成旧格式前驱/后继数组
 *             d. A*最短路径规划（FindRoute）
 *             e. 整合前驱后继到roadinfo结构
 *             f. 生成各类几何采样点（参考线、车道标线、逻辑边界、车道、边界）
 *             g. 写入共享内存并通过UDP发送关键数据
 *          4. 完成后继续消费队列中的下一项请求
 */
int main() {
    std::thread xodr_thread(receive_xodr_data);

    xodr request{};
    while (request_queue.WaitPop(&request))
    {
        try
        {
        printf("start_x = %.5lf\n\n",request.start_x);
        printf("start_y = %.5lf\n\n",request.start_y);
        printf("end_x = %.5lf\n\n",request.end_x);
        printf("end_y = %.5lf\n\n",request.end_y);
            
            //文件路径
            // const char* filepath = R"(/home/lenovo/VTD.2024.2/Runtime/Tools/ROD/DefaultProject/Odr/Maptest.xodr)";
            // const char* filepath = R"(/home/lenovo/MAP-SIM/NewMap/SHIZI.xodr)";
            const XodrFileSnapshot input_snapshot(request.filename);
            if (!input_snapshot.valid())
            {
                std::cerr << "拒绝OpenDRIVE请求，无法建立一致输入快照: "
                          << input_snapshot.error() << std::endl;
                continue;
            }
            const char *filepath = input_snapshot.path().c_str();
            {
                const odr::OpenDriveMap validated_map(filepath);
                if (!validated_map.is_valid()) {
                    std::cerr << "拒绝解析无效OpenDRIVE文件: " << validated_map.get_parse_error() << std::endl;
                    continue;
                }
                std::string compatibility_error;
                if (!validate_legacy_v1_map(validated_map, &compatibility_error)) {
                    std::cerr << "拒绝发布无法由legacy V1安全表示的地图: "
                              << compatibility_error << std::endl;
                    continue;
                }
            }

            reset_legacy_output_state();
            //获取地图信息
            const LegacyRoadSlotMap road_slots = getlaneinfo(filepath);
            getxmlinfo(filepath, road_slots);
            
            const odr::OpenDriveMap topology_map(filepath);
            std::string topology_error;
            if (!populate_legacy_topology(topology_map, &topology_error))
            {
                std::cerr << "拒绝发布无法由legacy V1安全表示的拓扑: "
                          << topology_error << std::endl;
                continue;
            }
            
            // Preserve direction through route search. The historical payload
            // contains only road IDs, so a decreasing-s traversal must reject
            // the frame instead of silently publishing the opposite route.
            const std::vector<RouteRoad> detailed_route = FindRouteDetailed(
                filepath, request.start_x, request.start_y,
                request.end_x, request.end_y,
                &startST_global, &goalST_global);
            std::string route_error;
            if (!encode_legacy_v1_route(detailed_route, &myMap,
                                        &route_error))
            {
                std::cerr << "拒绝发布legacy V1导航路径: " << route_error
                          << std::endl;
                continue;
            }
            
            // std::cout << "Shortest path: "<< std::endl;
            for (std::map<int, int>::iterator it = myMap.begin(); it != myMap.end(); ++it) {
                std::cout <<  " Road ID: " << it->second << std::endl;
            }
            cout << endl;

            copy_sparse_topology_to_roadinfo(road_slots);

            std::cout << "Legacy RoadInfo built for " << road_slots.size() << " roads" << std::endl;

            //打点函数
            parse_referenceline_point(filepath);
            parse_roadmark_point(filepath);
            parse_logical_roadmark_point(filepath);
            parse_lane_point(filepath);
            parse_border_point(filepath);

            // 写入共享内存
            if (!write_to_shared_memory()) {
                std::cerr << "Failed to write to shared memory" << std::endl;
                continue;
            }
        }
        catch (const std::exception& exception)
        {
            std::cerr << "OpenDRIVE请求处理失败，已跳过 '" << request.filename
                      << "': " << exception.what() << std::endl;
        }
        catch (...)
        {
            std::cerr << "OpenDRIVE请求处理发生未知异常，已跳过 '"
                      << request.filename << "'" << std::endl;
        }
    }
    
    xodr_thread.join(); // 在程序结束前确保线程被正确清理
    return 0;
}
