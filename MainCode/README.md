# NewMap - OpenDRIVE 高精地图解析与路径规划系统

> 本文件描述兼容既有 UDP/共享内存协议的历史应用。解析器、方向化导航和 OSI 3.7 的当前构建与 API 请先阅读项目根目录的 [README](../README.md)。

## 项目概述

本项目是一个基于 **OpenDRIVE (.xodr)** 标准的高精地图解析与路径规划系统，运行于 Linux 环境下（目标平台为 VTD 仿真环境）。系统能够实时接收地图文件和起终点坐标，完成地图解析、路径规划和数据分发。

## 目录结构

```
MainCode/
├── include/
│   ├── FindRoute.h      # 路径搜索模块头文件（数据结构定义与函数声明）
│   ├── LegacyLaneTopology.h # 公共拓扑到旧固定数组的检查与转换
│   └── tinyxml2.h       # tinyxml2 XML解析库头文件
├── src/
│   ├── main.cpp          # 主程序（地图解析、几何采样、数据通信）
│   ├── FindRoute.cpp     # 路径搜索模块实现（A*算法、地图拓扑构建）
│   └── tinyxml2.cpp      # tinyxml2 XML解析库实现
└── README.md             # 本文件
```

## 核心功能

### 1. OpenDRIVE 地图解析

解析 `.xodr` 格式的高精地图文件，提取以下信息：

| 信息类型 | 说明 |
|---------|------|
| **道路基本信息** | 道路ID、长度、类型 |
| **车道信息** | 车道ID、类型、宽度（多项式）、限速 |
| **车道标线** | 类型（实线/虚线）、颜色、宽高 |
| **道路连接关系** | 道路级别的前驱/后继（直连和经由junction） |
| **车道连接关系** | 车道级别的前驱/后继映射 |
| **交通设施** | 信号灯、交通标志牌、地面标识 |
| **几何信息** | 参考线偏航角、几何变化点坐标 |

### 2. 路径规划（A\* 算法）

基于 **A\* 启发式搜索算法** 实现道路级别的方向化最短路径规划：

- **图结构**：以 `road × (+s/-s)` 为节点，按 RHT/LHT、lane link、contactPoint 和 junction laneLink 建边
- **代价与启发式**：道路几何长度计费，并按图代价/几何距离比例缩放启发式以保持可采纳性
- **搜索实现**：priority queue、stale-entry 检查，不再依赖 BFS 预检查或固定迭代上限
- **坐标匹配**：在可驾驶车道面粗采样后局部优化，保留匹配得到的 s/t 与道路方向
- **推荐接口**：`FindRouteDetailed()` 返回字符串 road ID 与 `increasing_s`；旧 `FindRoute()` 仅兼容数字 ID

### 3. 坐标转换

支持将笛卡尔坐标 (x, y, z) 转换为道路 Frenet 坐标系的 ST 坐标：

- **s 坐标**：沿道路参考线的纵向距离（米）
- **t 坐标**：垂直于参考线的横向偏移（米，左正右负）

### 4. 几何采样点生成

为地图的各种几何元素生成采样点，供下游模块使用：

| 采样类型 | 函数 | 采样策略 |
|---------|------|---------|
| **参考线** | `parse_referenceline_point()` | 在几何变化点位置采样 |
| **车道标线** | `parse_roadmark_point()` | 均匀100点/道路，最小间距2m |
| **逻辑边界** | `parse_logical_roadmark_point()` | 仅在关键点采样（宽度变化点、几何变化点） |
| **车道中心线** | `parse_lane_point()` | 均匀100点/道路，最小间距2m |
| **边界线** | `parse_border_point()` | 最外侧车道外偏1.5m |

### 5. 进程间通信

支持多种通信方式将解析结果传递给其他进程：

| 通信方式 | 端口/Key | 数据内容 |
|---------|---------|---------|
| **UDP 接收** | 端口 8080 | 地图文件名 + 起终点坐标 |
| **UDP 发送** | 端口 9800 | 起终点 ST 坐标 |
| **UDP 发送** | 端口 9801 | 逻辑边界点数据 |
| **共享内存** | key 0x678 | 完整地图数据（道路信息、采样点、连接关系等） |

## 数据流程图

```
UDP接收(8080端口)
    │
    ▼
┌──────────────┐
│ 地图文件解析  │
│ getlaneinfo()│  ──→ 道路/车道基本信息
│ getxmlinfo() │  ──→ 几何偏航角/宽度系数/限速
└──────┬───────┘
       │
       ▼
┌──────────────────────────┐
│ 连接关系解析              │
│ BuildLaneTopology()      │ ──→ 结构化车道级前驱/后继
│ populate_legacy_topology()│ ──→ V1 容量校验与固定数组
└──────┬───────────────────┘
       │
       ▼
┌──────────────┐
│ 路径规划     │
│ FindRoute()  │  ──→ A*最短路径（道路ID序列）
└──────┬───────┘
       │
       ▼
┌──────────────────────────────┐
│ 几何采样点生成                │
│ parse_referenceline_point()  │ ──→ 参考线点
│ parse_roadmark_point()       │ ──→ 车道标线点
│ parse_logical_roadmark_point()│──→ 逻辑边界点
│ parse_lane_point()           │ ──→ 车道中心线点
│ parse_border_point()         │ ──→ 边界线点
└──────┬───────────────────────┘
       │
       ▼
┌──────────────────────┐
│ 数据输出              │
│ write_to_shared_memory│ ──→ 共享内存（完整数据）
│ sendSTCoordinatesUDP  │ ──→ UDP:9800（ST坐标）
│ sendLogicBoundaryUDP  │ ──→ UDP:9801（逻辑边界）
└──────────────────────┘
```

## 关键数据结构

### ID 唯一化规则

由于不同道路可能有相同编号的车道（如都有 -1、-2 车道），系统使用以下规则生成唯一ID：

| 实体 | 唯一ID计算公式 | 示例 |
|------|--------------|------|
| 车道 | `laneId + roadId × 10` | 道路5的-1车道 → -1 + 50 = 49 |
| 标线 | `laneId + roadId × 20` | 道路5的-1车道标线 → -1 + 100 = 99 |

### 车道宽度多项式

OpenDRIVE 标准中车道宽度使用三次多项式表示：

$$width(ds) = a + b \cdot ds + c \cdot ds^2 + d \cdot ds^3$$

其中 $ds$ 为从该宽度段起始位置 (`sOffset`) 开始的局部距离。

### 数组索引映射

对于负数车道ID在数组中的索引映射：
- 正数车道ID → 直接使用
- 负数车道ID → 加20（如 -1 → 19，-2 → 18）

## 依赖项

- **OpenDriveMap (odr库)**：OpenDRIVE 地图解析核心库，提供道路几何计算
- **tinyxml2**：轻量级 XML 解析库，用于直接读取 .xodr 文件中的特定属性
- **POSIX API**：共享内存（System V shm）、Socket、线程等

## 运行环境

- **操作系统**：Linux（Ubuntu推荐；核心库和测试也支持 macOS）
- **编译器**：支持 C++14 的 GCC/Clang
- **构建系统**：CMake
- **仿真环境**：VTD 2024.2（可选，用于接收 UDP 指令）

## 编译与运行

```bash
# 在项目根目录下
mkdir -p build && cd build
cmake ..
make

# 运行程序（程序启动后在8080端口等待UDP数据）
./NewMap
```

## 通信协议

### UDP 请求数据包格式（端口 8080）

```c
#pragma pack(1)
struct xodr {
    char filename[100];  // OpenDRIVE文件名（不含路径）
    double start_x;      // 起点X坐标
    double start_y;      // 起点Y坐标
    double end_x;        // 终点X坐标
    double end_y;        // 终点Y坐标
};
```

### UDP 响应数据包格式（端口 9800）

```c
#pragma pack(1)
struct {
    STCoordinate startST;  // 起点ST坐标 {id, s, t}
    STCoordinate goalST;   // 终点ST坐标 {id, s, t}
};
```
