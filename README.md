# OpenDriveMapEngine (NewMap v0.7.0)

[![CI](https://github.com/AndanteL/OpenDriveMapEngine/actions/workflows/ci.yml/badge.svg)](https://github.com/AndanteL/OpenDriveMapEngine/actions/workflows/ci.yml)
[![C++14](https://img.shields.io/badge/C%2B%2B-14-blue.svg)](https://isocpp.org/)
[![CMake](https://img.shields.io/badge/CMake-%E2%89%A53.13-064F8C.svg)](https://cmake.org/)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

**OpenDriveMapEngine**（CMake 工程名 `NewMap`）是一个面向自动驾驶与仿真系统（如 VTD）的 **C++14 OpenDRIVE (`.xodr`) 高精地图解析、方向化车道/道路导航、V2 动态二进制快照与 System V 共享内存服务，以及 ASAM OSI 3.7.0 适配引擎**。

---

## 核心特性

- **防御式 OpenDRIVE 解析器（`OpenDrive`）**
  - 支持 `line`、`arc`、`spiral`、`paramPoly3` 参考线几何的校验与自适应采样；
  - 支持 `laneOffset`、`superelevation`、`crossfall`、`lane height`、`<width>` / `<border>`（按 OpenDRIVE 规则 `<width>` 优先）；
  - 支持 `roadMark` 分段、明细 `<type>/<line>`、双实线及虚线首尾裁剪、信号与道路物体解析及三维网格生成；
  - 解析失败时原子回退并返回可读错误位置，不产生半解析文档。
- **统一拓扑与方向化导航（`OpenDrive` + `NewMapRouting`）**
  - 公共 `BuildLaneTopology()` 同时驱动车道级导航、OSI 3.7.0 与 V2/V1 服务；
  - 车道级 `RoutingGraph` 严格按 RHT/LHT 行驶方向、可行驶车道类型、`contactPoint` 与 `junction laneLink` 构图；
  - 道路级方向化 A\*（`FindRouteDetailed`）支持任意字符串 `road_id` 与行驶方向 `increasing_s`，并输出起终点 Frenet `(s, t)` 坐标。
- **V2 动态二进制地图快照与共享内存服务（`NewMapV2Data` + `NewMapV2Ipc` + `NewMap`）**
  - 以固定头 + 19 个变长 `count + offset` Section 彻底取代旧版固定大数组，可承载任意规模地图（如 234 道路 / 1736 车道的 `odrviewer.xodr` 序列化仅约 3.82 MiB，服务端 `.bss` 仅约 12 KiB）；
  - 反序列化器按“不信任输入”设计，严格校验偏移连续性、乘法溢出、全部引用范围、有限浮点数与小端格式，并在失败时原子清空输出；
  - 复用 `NewMapIpc` 的奇偶世代 seqlock、写锁身份绑定、私有快照拷贝与 `0600` 权限，支持通过命令行参数或环境变量配置目录、端口、回传地址、payload 上限与 IPC key。
- **ASAM OSI 3.7.0 适配器（`NewMapOsi`，可选）**
  - 聚焦 `osi3::GroundTruth` 与 `osi3::HostVehicleData`，涵盖 `Lane`、`LogicalLane`、`ReferenceLine`、`TrafficSign`、`MovingObject` 和 `Route` 等结构映射。
- **兼容与验证**
  - 历史 V1 固定数组应用以可选目标 `NewMapLegacyV1`（`-DNEWMAP_BUILD_LEGACY_V1=ON`，默认关闭）保留在同一代码树中，避免分支分叉；
  - 24 项 CTest 自动化回归测试（含 7500 项 V2 逐 Section 损坏与变异 Fuzz 检查），并在 GitHub Actions 中持续执行 Ubuntu/macOS 构建与 ASan+UBSan 检测。

---

## 目录结构

```text
.
├── include/                 # 核心库头文件（OpenDrive、MapSnapshotV2、OsiGroundTruthBuilder）
├── src/                     # 核心库实现（解析器、几何、拓扑、路由图、V2 序列化、OSI 3.7.0）
├── MainCode/
│   ├── include/             # 路由接口、V2 运行时配置、共享内存传输、请求队列、旧版兼容头
│   ├── src/                 # V2 服务端 main_v2.cpp、FindRoute、SharedMemoryTransport、MapBlobTransport
│   └── legacy_v1/           # 历史固定数组 V1 服务端（仅 NEWMAP_BUILD_LEGACY_V1=ON 时编译）
├── cmake/                   # CMake 导出配置与 OSI 3.7.0 查找脚本
├── docs/
│   ├── MAP_PROTOCOL_V2.md          # V2 动态二进制容器与共享内存协议
│   ├── SHARED_MEMORY_PROTOCOL.md   # System V 控制段与 V1 兼容协议
│   └── OSI_3_7_MAPPING.md          # OpenDRIVE -> OSI 3.7.0 字段映射说明
├── tests/                   # 24 项单元测试、损坏/Fuzz 测试与回归数据（tests/data/）
├── .github/workflows/ci.yml # CI：Ubuntu/macOS 核心测试、V2+V1 应用测试、ASan+UBSan
└── *.xodr                   # 回归样例地图（含复杂样例 odrviewer.xodr）
```

---

## 组件与 CMake 选项

### CMake 选项

| 选项 | 默认值 | 说明 |
|---|---:|---|
| `NEWMAP_BUILD_APP` | `ON` | 构建 V2 UDP/共享内存地图服务可执行文件 `NewMap` |
| `NEWMAP_BUILD_LEGACY_V1` | `OFF` | 构建历史固定数组 V1 应用 `NewMapLegacyV1` 及对应 8 项兼容采样测试 |
| `NEWMAP_BUILD_OSI` | `OFF` | 构建 OSI 3.7.0 适配器 `NewMapOsi` 及 5 项 OSI 测试（需提供 `NEWMAP_OSI_ROOT`） |
| `NEWMAP_BUILD_TESTS` | `ON` | 构建并注册 CTest 单元测试与回归测试 |

### 库与可执行目标

| 目标 | 平台 | 职责 |
|---|---|---|
| `OpenDrive` | 跨平台 | OpenDRIVE 解析、几何采样、网格生成、公共车道拓扑与 `RoutingGraph` |
| `NewMapV2Data` | 跨平台 | `MapSnapshotV2` 构建、校验与小端二进制序列化/反序列化 |
| `NewMapRouting` | 跨平台 | 世界坐标到道路 Frenet 匹配与道路级方向化 A\*（`FindRouteDetailed` / `FindRoute`） |
| `NewMapLegacyTopology` | 跨平台 | 公共拓扑到 V1 固定数组的编码与校验 |
| `NewMapIpc` | UNIX | System V 共享内存控制段（奇偶世代 seqlock、写锁绑定、异常恢复） |
| `NewMapV2Ipc` | UNIX | V2 字节流发布与稳定快照读取（`PublishMapBlobSystemV` / `ReadMapBlobSystemV`） |
| `NewMapOsi` | 跨平台（可选） | OpenDRIVE 到 OSI 3.7.0 `GroundTruth` / `HostVehicleData` 转换 |
| `NewMap` | UNIX（默认应用） | V2 UDP 地图请求监听、路径规划与共享内存发布服务 |
| `NewMapLegacyV1` | UNIX（可选） | 历史 V1 固定数组服务（仅兼容旧下游时开启） |

---

## 快速构建与测试

### 1. 构建 V2 应用与核心测试（推荐）

```bash
cmake -S . -B build-v2 \
  -DCMAKE_BUILD_TYPE=Release \
  -DNEWMAP_BUILD_APP=ON \
  -DNEWMAP_BUILD_TESTS=ON \
  -DNEWMAP_BUILD_OSI=OFF
cmake --build build-v2 -j
ctest --test-dir build-v2 --output-on-failure
```

### 2. 仅构建核心库与测试（不含服务端）

```bash
cmake -S . -B build-core \
  -DNEWMAP_BUILD_APP=OFF \
  -DNEWMAP_BUILD_OSI=OFF \
  -DNEWMAP_BUILD_TESTS=ON
cmake --build build-core -j
ctest --test-dir build-core --output-on-failure
```

### 3. 同时构建 V2 + 历史 V1 兼容应用与全部 24 项测试

```bash
cmake -S . -B build-all \
  -DNEWMAP_BUILD_APP=ON \
  -DNEWMAP_BUILD_LEGACY_V1=ON \
  -DNEWMAP_BUILD_TESTS=ON
cmake --build build-all -j
ctest --test-dir build-all --output-on-failure
```

### 4. 开启 ASan + UBSan 运行全部测试

```bash
cmake -S . -B build-san \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer" \
  -DNEWMAP_BUILD_APP=ON \
  -DNEWMAP_BUILD_LEGACY_V1=ON \
  -DNEWMAP_BUILD_TESTS=ON
cmake --build build-san -j
ctest --test-dir build-san --output-on-failure
```

### 5. 构建 OSI 3.7.0 适配器

需要官方 **OSI v3.7.0** 与与其生成代码兼容的 **Protobuf**（项目会严格校验 OSI 版本必须为 `3.7.0`，并兼容官方安装包中 `_targets`/`-targets` 文件名不一致的问题）：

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

### 6. 安装与下游 CMake 集成

```bash
cmake --install build-v2 --prefix /opt/opendrive-map-engine
```

在下游工程的 `CMakeLists.txt` 中通过 `find_package` 引入：

```cmake
find_package(OpenDrive REQUIRED)
target_link_libraries(your_target PRIVATE
  OpenDrive::OpenDrive
  OpenDrive::NewMapV2Data
  OpenDrive::NewMapRouting
)
```

---

## V2 服务端运行与配置

V2 服务端 `NewMap` 通过 UDP 接收地图文件名和起终点世界坐标，对源 `.xodr` 制作私有快照后完成解析、方向化路径规划与 `MapSnapshotV2` 序列化，再通过 System V 共享内存发布并回传起终点 ST 坐标。

所有运行时参数均支持**命令行选项**与**环境变量**（优先级：**命令行 > 环境变量 > 默认值**，运行 `./NewMap --help` 查看完整帮助）：

| 命令行参数 | 环境变量 | 默认值 | 说明 |
|---|---|---|---|
| `--base-path <dir>` | `NEWMAP_BASE_PATH` | `./` | `.xodr` 地图根目录（自动补齐末尾 `/`） |
| `--request-port <1..65535>` | `NEWMAP_REQUEST_PORT` | `8080` | UDP 请求监听端口 |
| `--st-port <1..65535>` | `NEWMAP_ST_PORT` | `9800` | 起终点 ST 坐标 UDP 回传端口 |
| `--st-host <ipv4>` | `NEWMAP_ST_HOST` | `127.0.0.1` | ST 坐标 UDP 回传目标 IPv4 地址 |
| `--max-payload-bytes <size>` | `NEWMAP_MAX_PAYLOAD_BYTES` | `64M` | 允许发布的 V2 快照最大字节数（支持 `K`/`M`/`G`/`KiB`/`MiB`/`GiB`） |
| `--payload-floor-bytes <size>` | `NEWMAP_PAYLOAD_FLOOR_BYTES` | 同 `max-payload-bytes` | System V 共享内存高水位预分配容量（不能超过 `max-payload-bytes`） |
| `--max-snapshot-bytes <size>` | `NEWMAP_MAX_SNAPSHOT_BYTES` | `512M` | 输入 `.xodr` 私有快照最大字节数 |
| `--payload-key <int\|0xhex>` | `NEWMAP_PAYLOAD_KEY` | `0x2678` | System V payload 共享内存 key |
| `--control-key <int\|0xhex>` | `NEWMAP_CONTROL_KEY` | `0x2679` | System V 控制段共享内存 key |
| `--semaphore-key <int\|0xhex>` | `NEWMAP_SEMAPHORE_KEY` | `0x267a` | System V 写锁信号量 key |

启动示例：

```bash
./build-v2/NewMap \
  --base-path /opt/vtd/maps \
  --request-port 8080 \
  --st-host 127.0.0.1 \
  --st-port 9800 \
  --max-payload-bytes 128M
```

完整二进制布局、控制段同步机制与旧版 V1 兼容协议分别见：
- [V2 地图共享内存协议](docs/MAP_PROTOCOL_V2.md)
- [System V 共享内存协议（控制段与 V1 兼容）](docs/SHARED_MEMORY_PROTOCOL.md)
- [V1 历史应用说明](MainCode/README.md)

---

## C++ API 最小示例

### 1. 解析 OpenDRIVE

解析失败必须先处理，不能继续使用半解析文档：

```cpp
#include <OpenDriveMap.h>

odr::OpenDriveMap map("map.xodr");
if (!map.is_valid())
    throw std::runtime_error(map.get_parse_error());
```

> **支持范围说明**：当前实现覆盖 `line`、`arc`、`spiral`、`paramPoly3`、`<width>`/`<border>`、`laneOffset`、`superelevation`、`crossfall`、`lane height`、`roadMark` 明细、拓扑链接、`signal validity` 与网格保护；尚未实现旧式 planView `<poly3>` 与 lateral profile `<shape>`。`is_valid()` 执行本解析器依赖的结构与数值语义校验，但不等同于完整 ASAM OpenDRIVE XSD 验证。

### 2. 车道级与道路级导航

严格车道级路径使用 `OpenDriveMap::get_routing_graph()`（遵循 RHT/LHT 行驶方向并过滤不可行驶车道）：

```cpp
odr::RoutingGraph graph = map.get_routing_graph();
std::vector<odr::LaneKey> path = graph.shortest_path(start_lane, goal_lane);
```

从世界坐标搜索道路级路径时，优先使用保留字符串 `road_id` 与行驶方向的 `FindRouteDetailed()`：

```cpp
#include <FindRoute.h>

STCoordinate start_st;
STCoordinate goal_st;
std::vector<RouteRoad> roads = FindRouteDetailed(
    "map.xodr", start_x, start_y, goal_x, goal_y, &start_st, &goal_st);
```

`RouteRoad::increasing_s` 表示沿参考线 `s` 增大的方向行驶。旧接口 `FindRoute()` 仍保留以兼容纯数字 road ID，新代码建议使用 `FindRouteDetailed()`。输入无航向时，重叠道路或路口中心仍可能存在坐标匹配歧义。

### 3. 读取 V2 共享内存快照

```cpp
#include <MapBlobTransport.h>
#include <MapSnapshotV2.h>

newmap::ipc::SharedMemoryReadOptions options;
options.control_key = 0x2679;
options.max_payload_size = 64U * 1024U * 1024U;

std::vector<std::uint8_t> bytes;
newmap::ipc::SharedMemoryControlSnapshot control;
std::string error;
if (!newmap::ipc::ReadMapBlobSystemV(options, &bytes, &control, &error))
    throw std::runtime_error(error);

newmap::v2::MapSnapshotV2 snapshot;
if (!newmap::v2::MapSnapshotV2::Deserialize(bytes.data(), bytes.size(), &snapshot, &error))
    throw std::runtime_error(error);
```

### 4. 生成 OSI 3.7.0 帧

完整字段映射见 [OSI 3.7 映射说明](docs/OSI_3_7_MAPPING.md)：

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

`static_map_ground_truth()` 仅返回可复用的静态地图片段；完整可发送帧请使用 `BuildGroundTruth()`。

---

## 测试覆盖与样例地图

启用 `-DNEWMAP_BUILD_TESTS=ON -DNEWMAP_BUILD_LEGACY_V1=ON` 时，CTest 共运行 **24 项**测试（开启 OSI 时额外增加 5 项 OSI 测试）：

| 类别 | 测试项 |
|---|---|
| 几何与解析 | `parser_core`、`geometry_unit`（向量数学、Line/Arc/Spiral/ParamPoly3、Poly3/CubicSpline/CubicBezier、RefLine） |
| 拓扑与导航 | `lane_topology`、`routing_graph`、`routing_lane_direction`、`routing_directional`、`routing_real_maps` |
| V2 协议与服务 | `map_snapshot_v2`、`map_snapshot_v2_corruption`（19 个 Section 逐项损坏 + 变异 Fuzz，7500 项检查）、`map_blob_transport`、`v2_app_config` |
| 传输与队列 | `shared_memory_transport`、`map_request_queue` |
| V1 兼容与 ABI | `legacy_lane_topology`、`legacy_value_parsing`、`legacy_map_abi` 以及 8 项 `legacy_*` 采样边界/拓扑回归测试 |
| OSI 3.7.0（可选） | `osi_ground_truth_shizi`、`osi_ground_truth_crossing`、`osi_ground_truth_signal_default_validity`、`osi_ground_truth_zero_width_connection`、`osi_ground_truth_cross_section_marking` |

仓库内置 9 份有效回归地图（`1111`、`1126`、`2222`、`4444`、`5555`、`Crossing8Course`、`SHIZI`、`xingche1`、`odrviewer`）；另含 1 份故意损坏的负例地图 `zhidao.xodr`（byte offset 9717 处 XML 标签损坏，用于验证解析器原子报错行为）。

---

## 许可证与第三方组件

本项目整体采用 [GNU General Public License v3.0 (GPLv3)](LICENSE) 开源协议。仓库内嵌的以下 GPLv3 兼容第三方组件及样例保留其原有许可证与版权声明：

- **libOpenDRIVE**（核心几何/网格演进基础）— Apache License 2.0
- **odrSpiral**（VIRES Simulationstechnologie GmbH）— Apache License 2.0
- **pugixml 1.14** — MIT License
- **earcut.hpp**（Mapbox）— ISC License
- **tinyxml2**（仅用于可选 `NEWMAP_BUILD_LEGACY_V1` 目标）— zlib License
- **odrviewer.xodr**（样例地图）— MIT License
