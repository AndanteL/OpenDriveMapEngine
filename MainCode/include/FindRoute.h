/**
 * @file FindRoute.h
 * @brief 路径搜索模块头文件
 * @details 定义了路径搜索所需的数据结构和函数声明，
 *          包括点、道路、边、ST坐标等结构体，
 *          以及基于A*算法的最短路径搜索接口。
 * @author LiMinghao
 * @date 2024-12-14
 */

#ifndef NEWMAP_FINDROUTE_H
#define NEWMAP_FINDROUTE_H

/* ==================== 标准库头文件 ==================== */
#include <map>
#include <string>
#include <vector>

/* ==================== 数据结构定义 ==================== */

/**
 * @brief 三维几何点结构
 * @details 用于表示地图中的空间坐标点（笛卡尔坐标系）
 */
struct Point {
    Point(double x = 0.0, double y = 0.0, double z = 0.0) : x(x), y(y), z(z) {}

    double x;                  // X坐标
    double y;                  // Y坐标
    double z;                  // Z坐标
};

/**
 * @brief 道路节点结构
 * @details 存储从OpenDRIVE地图中解析出的单条道路的基本信息，
 *          作为路径搜索图中的节点使用
 */
struct Road {
    std::string roadId;                // 道路ID（来自OpenDRIVE文件）
    double length;                     // 道路长度（单位：米）
    std::vector<Point> geometryPoints; // 道路的几何采样点序列
};

/**
 * @brief 图的边结构
 * @details 表示路径搜索图中两个道路节点之间的连接关系
 */
struct Edge {
    int to;                 // 目标节点在道路数组中的索引
    double cost;            // 边的权重（通常为道路长度）
};

/**
 * @brief ST坐标结构（Frenet坐标系）
 * @details 用于表示道路参考线坐标系下的位置，
 *          s为沿参考线方向的纵向距离，t为垂直于参考线的横向偏移
 * @note 使用 #pragma pack(1) 确保内存对齐为1字节，便于网络传输和共享内存通信
 */
#pragma pack(push, 1)
struct STCoordinate {
    STCoordinate(int id = -1, double s = 0.0, double t = 0.0) : id(id), s(s), t(t) {}

    int id;                 // 数字道路ID；原始ID非数字时为-1
    double s;               // 沿参考线的纵向坐标（单位：米）
    double t;               // 垂直于参考线的横向坐标（单位：米，左正右负）
};
#pragma pack(pop)

/**
 * @brief 附近道路信息结构
 * @details 存储某个位置前方和后方的相邻道路信息及其距离
 */
struct NearbyRoadInfo {
    std::vector<int> forwardRoads;    // 前方路段索引列表
    std::vector<double> forwardDist;  // 前方路段对应距离
    std::vector<int> backwardRoads;   // 后方路段索引列表
    std::vector<double> backwardDist; // 后方路段对应距离
};

/**
 * @brief A road traversal with the direction preserved.
 * @details increasing_s=true means travel from the road's start contact toward
 *          its end contact; false means travel toward decreasing OpenDRIVE s.
 */
struct RouteRoad {
    std::string road_id;
    bool increasing_s;
};

struct RouteSearchOptions {
    // A coordinate farther than this distance from every traversable lane is
    // rejected instead of being forced onto an unrelated road.
    double maximum_match_distance = 20.0;
};

// Legacy process-wide outputs used by the UDP/shared-memory application.
// New code should pass explicit output pointers to FindRouteDetailed(), which
// is reentrant and does not mutate these globals.
extern STCoordinate startST_global;
extern STCoordinate goalST_global;

/* ==================== 函数声明 ==================== */

/**
 * @brief 根据坐标点查找最近的道路节点
 * @param roads 道路列表
 * @param point 目标坐标点
 * @param filename OpenDRIVE地图文件路径
 * @return 最近道路节点在roads数组中的索引，未找到返回-1
 */
int findClosestNode(const std::vector<Road> &roads, const Point &point, const std::string &filename);

/**
 * @brief Direction-preserving route API using native string OpenDRIVE IDs.
 * @return Ordered road traversals, or an empty vector if no legal route exists.
 */
std::vector<RouteRoad> FindRouteDetailed(const std::string& filename,
                                         double start_x,
                                         double start_y,
                                         double goal_x,
                                         double goal_y,
                                         STCoordinate* matched_start = nullptr,
                                         STCoordinate* matched_goal = nullptr);

std::vector<RouteRoad> FindRouteDetailed(const std::string& filename,
                                         double start_x,
                                         double start_y,
                                         double goal_x,
                                         double goal_y,
                                         const RouteSearchOptions& options,
                                         STCoordinate* matched_start = nullptr,
                                         STCoordinate* matched_goal = nullptr);

/**
 * @brief 基于A*算法的最短路径搜索
 * @param filename OpenDRIVE地图文件路径
 * @param start_x 起点X坐标
 * @param start_y 起点Y坐标
 * @param goal_x 终点X坐标
 * @param goal_y 终点Y坐标
 * @return 路径结果，key为路径序号（从0开始），value为道路ID
 */
std::map<int, int> FindRoute(const std::string& filename, double start_x, double start_y, double goal_x, double goal_y);

#endif //NEWMAP_FINDROUTE_H
