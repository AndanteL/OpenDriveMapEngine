# OSI 3.7.0 映射说明

实现位于 `OsiGroundTruthBuilder`，只面向 OSI v3.7.0 的 `GroundTruth` 与 `HostVehicleData` 协议。相关依据为官方 [GroundTruth](https://opensimulationinterface.github.io/osi-antora-generator/asamosi/V3.7.0/gen/structosi3_1_1GroundTruth.html) 和 [HostVehicleData](https://opensimulationinterface.github.io/osi-antora-generator/asamosi/V3.7.0/gen/structosi3_1_1HostVehicleData.html) 文档。

## 静态地图映射

| OpenDRIVE 输入 | OSI 3.7 输出 | 处理方式 |
|---|---|---|
| road planView | `ReferenceLine` | 一条 road 对应一条按递增 s 采样的参考线，XY 误差阈值不大于 5 cm |
| 非零 lane | `Lane`、`LogicalLane` | 每个 laneSection 分段输出；类型、RHT/LHT、双向车道和邻接关系被保留 |
| lane 外边界 | `LogicalLaneBoundary` | 使用参考线 s/t 和世界坐标；passing rule 来自 `laneChange` |
| lane roadMark | `LaneBoundary` | lane marking 不进入 `GroundTruth.road_marking`；支持颜色、宽高、双线与 dash 状态；跨 laneSection 的 `sOffset` 保留分段和 dash 相位 |
| lane/road/junction link | Logical/physical lane connection | 拓扑相对 ReferenceLine 的 begin/end 构造，不复用按实际行驶方向建立的导航图 |
| 静态 signal | `TrafficSign` | 有有效宽高时输出；保留 country、revision、type/subtype code 和 value |
| 动态 signal | 不自动输出 | OpenDRIVE signal 没有 OSI 灯泡的实时 color/icon/mode，必须由仿真器注入 `TrafficLight` |

`median`、`curb`、`tram`、`rail` LogicalLane 按 OSI 说明不填写 `physical_lane_reference`。其余 OpenDRIVE lane 当前按一条 LogicalLane 对一条物理 `Lane` 构建；这对普通分隔车道可用，但尚未把无物理分隔的逻辑路径或整个 junction surface 聚合成共享的 `TYPE_INTERSECTION` 物理 Lane，也不会自动生成 `overlapping_lane`。这是物理区域建模工作，不能通过复制 ID 伪造。若调用方提供的静态结构含 overlap，Route 连续性校验会识别它。若 `OpenDriveMap` 使用 `center_map=true`，builder 会写入 `proj_frame_offset.position`，恢复原地图的 x/y 世界坐标偏移。

当前有效样例没有实际 `<object>` 元素。OpenDRIVE road object 尚未自动转成 `StationaryObject`；具有场景语义的静态物体可通过 `GroundTruthFrame::runtime_stationary_objects` 明确注入。

## 动态 GroundTruth

`GroundTruthFrame` 由调用方提供：

- `host_vehicle`：同时生成 `GroundTruth.host_vehicle_id` 与对应的 host `MovingObject`；
- `other_moving_objects`；
- `runtime_stationary_objects`；
- `runtime_traffic_signs`；
- `runtime_traffic_lights`；
- `runtime_road_markings`，用于地面箭头、文字等非 lane marking。

所有静态 OpenDRIVE 派生 ID 位于 `uint64_t` 高半区，调用方动态 ID 必须位于低半区。builder 拒绝全局重复 ID、`UINT64_MAX`、非有限浮点数、非正 bounding box 和 GroundTruth 中关键的 `UNKNOWN` 枚举。运行时 `TrafficSign`、`TrafficLight`、`RoadMarking` 的 `assigned_lane_id` 与 `logical_lane_assignment`，以及 supplementary sign arrow 的 `lane_id`，都必须引用本 builder 静态地图中对应类型的 `Lane`/`LogicalLane`；悬空或物理/逻辑类型错配的引用不会原样透传。

## HostVehicleData

一个 `HostVehicleState` 同时承载真实主车状态与车载估计，但两者不会互相复制：

- `ground_truth` 以 bounding-box center 为参考点，写入 host `MovingObject::BaseMoving`；
- `onboard_localization` 以 bounding-box center 为参考点，只写调用方显式提供的定位估计；
- `onboard_motion` 以后轴中点为参考点，只写调用方显式提供的运动估计；
- 不使用已弃用的 `HostVehicleData.location` 与 `location_rmse`；
- basics、powertrain、brake、steering 均按可选输入赋值并检查范围；
- `planned_route` 只在调用方提供时复制，且校验 route ID、LogicalLane 引用、非零长度和 s 范围；一个 RouteSegment 内的 LogicalLaneSegment 必须经邻接关系形成连续区域，相邻 RouteSegment 必须按 LogicalLane predecessor/successor 端点连接。`start_s > end_s` 的反向遍历仍被保留。

道路级 `FindRouteDetailed()` 返回的是 road ID 与方向，不会自动伪造成 OSI Route。调用方应使用 `OsiGroundTruthBuilder::LogicalLaneId()` 将经过严格车道规划得到的 `LaneKey` 转为 OSI LogicalLane ID，再构造 `Route::LogicalLaneSegment`。

## 尚未自动推断的语义

- 各国 OpenDRIVE signal code 到 OSI TrafficSign 细分枚举的完整目录映射；当前使用 `TYPE_OTHER` 并保留原始 code/subcode。
- 交通灯每个灯泡的实时状态。
- 地面箭头、文字等 `RoadMarking` 的明确语义。
- 无物理分隔的 LogicalLane 共享物理 Lane、junction surface 聚合以及 overlap 关系的自动构建。
- HVD wheels、motor 和 automated-driving-function 等当前业务未提供的数据。

缺少可靠来源的字段保持未设置，避免把几何推断或 GroundTruth 冒充成车载实际信号。
