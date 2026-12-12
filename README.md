# NewMap

NewMap 是一个 C++14 OpenDRIVE 解析、车道/道路导航和 OSI 3.7.0 输出项目。当前 OSI 适配范围聚焦于 `osi3::GroundTruth` 与 `osi3::HostVehicleData`，并包含它们实际依赖的 Lane、LogicalLane、ReferenceLine、TrafficSign、MovingObject 和 Route 等嵌套结构。

## 构建与测试

只构建解析、路由和核心测试：

```bash
cmake -S . -B build-core \
  -DNEWMAP_BUILD_APP=OFF \
  -DNEWMAP_BUILD_OSI=OFF \
  -DNEWMAP_BUILD_TESTS=ON
cmake --build build-core -j
ctest --test-dir build-core --output-on-failure
```

构建历史 UDP/共享内存应用：

```bash
cmake -S . -B build-app \
  -DNEWMAP_BUILD_APP=ON \
  -DNEWMAP_BUILD_OSI=OFF
cmake --build build-app -j
ctest --test-dir build-app --output-on-failure
```

共享内存发布已拆成可单测的 `NewMapIpc`：它保留旧 payload 字节顺序，按真实路径长度计算布局，使用 V2 控制段奇偶世代、固定 payload/semaphore 身份绑定和标准 V1 schema 校验防止升级后的 reader 接受撕裂帧或错误 ABI，并将默认权限从 `0777` 收紧为 `0600`。协议、reader 流程、bootstrap 故障恢复和内存限制见 [System V 共享内存协议](docs/SHARED_MEMORY_PROTOCOL.md)。

构建 OSI 适配器需要官方 OSI v3.7.0 和与其生成代码兼容的 Protobuf：

```bash
cmake -S . -B build-osi \
  -DNEWMAP_BUILD_APP=OFF \
  -DNEWMAP_BUILD_OSI=ON \
  -DNEWMAP_BUILD_TESTS=ON \
  -DNEWMAP_OSI_ROOT=/absolute/path/to/osi-3.7.0-install \
  -DCMAKE_PREFIX_PATH=/absolute/path/to/protobuf-install
cmake --build build-osi -j
ctest --test-dir build-osi --output-on-failure
```

项目会检查 OSI 版本必须精确为 3.7.0，并兼容该版本官方安装包中 `_targets`/`-targets` 文件名不一致的问题。

## 解析器

解析失败必须先处理，不能继续使用半解析文档：

```cpp
#include <OpenDriveMap.h>

odr::OpenDriveMap map("map.xodr");
if (!map.is_valid())
    throw std::runtime_error(map.get_parse_error());
```

当前实现包括：

- `line`、`arc`、`spiral`、`paramPoly3` 的校验与自适应采样；
- lane `width` 与 `border`，二者同时存在时按 OpenDRIVE 规则让 `width` 优先；
- laneOffset、superelevation、crossfall、lane height；
- roadMark 分段、明细 `<type>/<line>`、双实线和虚线首尾裁剪；
- road/junction/lane link、signal validity、mesh 空数据保护；
- XML 原子失败与可读错误位置。

仍未实现旧式 planView `<poly3>` 和 lateral profile `<shape>`。`is_valid()` 还会执行本解析器依赖的结构/数值语义校验，例如必需且唯一的 road/junction/signal/lane ID、有限 geometry/profile、连续 planView、合法 laneSection/width 和严格整数 laneLink/validity。它仍不等同于完整 OpenDRIVE XSD 与全部 ASAM 语义规则验证。

## 导航

严格车道级路径使用 `OpenDriveMap::get_routing_graph()`。图边遵循 RHT/LHT 实际行驶方向，并处理 laneSection、road contactPoint 与 junction laneLink。公共 `BuildLaneTopology()` 同时供导航、OSI 和 legacy V1 使用；未声明的 lane link 只在同编号且不与显式互反声明冲突时补全：

```cpp
odr::RoutingGraph graph = map.get_routing_graph();
std::vector<odr::LaneKey> path = graph.shortest_path(start_lane, goal_lane);
```

从世界坐标搜索道路级路径时，优先使用保留字符串 road ID 和行驶方向的接口：

```cpp
#include <FindRoute.h>

STCoordinate start_st;
STCoordinate goal_st;
std::vector<RouteRoad> roads = FindRouteDetailed(
    "map.xodr", start_x, start_y, goal_x, goal_y, &start_st, &goal_st);
```

`RouteRoad::increasing_s` 表示沿 OpenDRIVE 参考线增大的方向行驶。旧 `FindRoute()` 仍保留，但只适合纯数字 road ID，并通过历史全局变量 `startST_global`/`goalST_global` 输出匹配结果；新代码应使用显式输出参数。

道路级 A* 当前按几何长度计费，并验证道路端点存在兼容车道；需要整段连续车道序列时应使用车道级 `RoutingGraph`。输入没有车辆航向时，重叠道路或路口中心仍可能存在坐标匹配歧义。

## OSI 3.7.0

完整字段映射见 [OSI 3.7 映射说明](docs/OSI_3_7_MAPPING.md)。最小用法：

```cpp
#include <OsiGroundTruthBuilder.h>

odr::OpenDriveMap map("map.xodr");
odr::osi::OsiGroundTruthBuilder builder(map);

odr::osi::HostVehicleState host;
host.id = 42;
host.timestamp = {12, 345};
host.geometry.dimension = {4.5, 1.8, 1.5};
host.geometry.bbcenter_to_rear = {-1.2, 0.0, -0.4};
host.geometry.bbcenter_to_front = {1.4, 0.0, -0.4};
host.geometry.ground_clearance = 0.15;
host.geometry.number_wheels = 4;
host.geometry.vehicle_type = osi3::MovingObject::VehicleClassification::TYPE_CAR;
host.geometry.vehicle_role = osi3::MovingObject::VehicleClassification::ROLE_CIVIL;
host.ground_truth.position = {100.0, 200.0, 1.0};

// 车载估计与 GroundTruth 分开赋值，未提供的 HVD 字段不会被伪造。
host.onboard_localization.position = {true, {100.2, 199.9, 1.0}};

odr::osi::GroundTruthFrame frame;
frame.host_vehicle = host;
osi3::GroundTruth ground_truth = builder.BuildGroundTruth(frame);
osi3::HostVehicleData host_vehicle_data = builder.BuildHostVehicleData(host);
```

`static_map_ground_truth()` 只是可复用的静态地图片段；可发送的完整帧必须使用 `BuildGroundTruth()`，由它补齐版本、时间戳、主车 ID 和主车 `MovingObject`。

## 样例与已知输入问题

回归覆盖仓库中的 8 个有效地图：`1111`、`1126`、`2222`、`4444`、`5555`、`Crossing8Course`、`SHIZI`、`xingche1`。`zhidao.xodr` 在 byte offset 9717 附近包含损坏的 XML 起始标签，现会明确失败而不会产生半张地图。

`MainCode` 是兼容既有 UDP/共享内存协议的历史应用，仍含非常大的固定数组和平台 ABI 假设；新集成建议直接使用 `OpenDrive`、`NewMapRouting` 与可选的 `NewMapOsi` 库。
