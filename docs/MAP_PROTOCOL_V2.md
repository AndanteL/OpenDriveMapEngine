# NewMap V2 地图共享内存协议

V2 替代历史固定数组载荷。目标不是扩大 `RoadInfo[100]`、`Ponit_3D[1024][20][100]` 等槽位，而是让每份地图只发布实际存在的记录。

## 传输层

V2 继续使用 System V 共享内存和独立控制段，默认 key：

| 对象 | key |
|---|---:|
| payload | `0x2678` |
| control | `0x2679` |
| writer semaphore | `0x267a` |

控制段仍提供奇数/偶数 generation、写锁身份绑定、实际 payload 长度和锁超时保护。V2 字节流放在控制的 `RoadInfo` section 中，因此现有 seqlock/身份校验代码可以复用；`ReadMapBlobSystemV()` 会按控制段长度只返回 V2 字节流，不把尾部 transport 字段暴露给解析器。

V2 不复用 V1 key，也不支持旧 reader 直接读取 V2 段。旧 V1 应用代码只作为可选兼容目标保留：

```bash
cmake -S . -B build -DNEWMAP_BUILD_LEGACY_V1=ON
```

默认关闭。

## V2 容器

所有整数和浮点记录按小端、固定宽度写入。容器结构：

```text
SnapshotHeader (96 B)
SectionEntry[kSectionCount] (40 B each)
section bytes ...
```

固定头包含：

- `magic = "NWMAPV2\0"`
- `version = 2`
- `header_size`
- `total_size`
- `section_count`
- route 标志、起终点道路索引和 ST
- `road_count`
- `route_count`

每个 section 描述：

```cpp
struct SectionEntry
{
    uint32_t id;
    uint64_t record_size;
    uint64_t count;
    uint64_t offset;
    uint64_t bytes;
};
```

读取器会检查：

- section id 完整且有序；
- `offset` 连续、`offset + bytes` 不越界，最后恰好结束于 `total_size`；
- `bytes == count * record_size`，并检查乘法溢出；
- 每条记录的结构尺寸与当前 V2 头文件一致；
- 所有字符串引用、道路/车道段/车道/点/拓扑/路线索引合法；
- 所有几何和数值有限。

## Sections

| id | 名称 | 记录 |
|---:|---|---|
| 1 | Strings | 原始 UTF-8 字节，`StringRef{offset,size}` 引用 |
| 2 | Roads | `RoadRecord` |
| 3 | LaneSections | `LaneSectionRecord`，含显式 `s0/end_s` |
| 4 | Lanes | `LaneRecord`，每 laneSection 一条 |
| 5 | Widths | `WidthRecord`，动态数量 |
| 6 | LanePoints | 车道中心线点 |
| 7 | BorderPoints | 车道外边界点 |
| 8 | RoadMarks | `RoadMarkRecord`，动态分段 |
| 9 | RoadMarkPoints | 标线采样点 |
| 10 | ReferencePoints | 道路参考线点，含 yaw |
| 11 | LogicPoints | 逻辑边界关键点 |
| 12 | LaneLinks | 物理 lane link，保留两端 contact point |
| 13 | RoutingEdges | 按 RHT/LHT 过滤后的有向可行驶边 |
| 14 | Signals | 交通信号原始字段 |
| 15 | SignalLanes | 信号/物体对 lane 的引用 |
| 16 | Objects | 道路物体 |
| 17 | ObjectCorners | 物体轮廓点 |
| 18 | ObjectRepeats | 物体重复记录 |
| 19 | Route | 道路级路径和 `increasing_s` |

所有数组长度由 `count` 决定，没有按 road/lane 维度的隐式上限。车道中心点、边界点、参考线点、标线点和逻辑点各自通过 `first_* + *_count` 关联所属对象。

`LaneRecord::width_source`：

- `0`：无宽度多项式（例如中心 lane 0）；
- `1`：`WidthRecord` 是 OpenDRIVE `<width>`；
- `2`：`WidthRecord` 是绝对 `<border>`。

`RoutingEdges` 仅包含 `driving/bidirectional/entry/exit/onRamp/offRamp/connectingRamp`，与道路级 A* 的可行驶类型集合一致。

## 容量与资源

- `RoadInfo`、点、拓扑、信号和物体不再有编译期数组维度。
- 计数上限受 `uint32_t`、记录字节数和接收端上限约束，避免损坏载荷导致无界分配。
- 单次 OpenDRIVE 输入快照上限默认为 512 MiB（可通过 `NEWMAP_MAX_SNAPSHOT_BYTES` 或 `--max-snapshot-bytes` 调整，支持 `K`/`M`/`G` 后缀）。
- 默认 payload 上限与共享内存高水位为 64 MiB（可通过 `NEWMAP_MAX_PAYLOAD_BYTES` / `--max-payload-bytes` 与 `NEWMAP_PAYLOAD_FLOOR_BYTES` / `--payload-floor-bytes` 调整）。若地图序列化后超过已创建持久段的容量，需要提高高水位并协调重建持久段。
- UDP 请求端口（默认 `8080`）、ST 回传目标（默认 `127.0.0.1:9800`）、地图目录（默认 `./`）和 IPC key 均支持环境变量（`NEWMAP_REQUEST_PORT`、`NEWMAP_ST_HOST`、`NEWMAP_ST_PORT`、`NEWMAP_BASE_PATH`、`NEWMAP_PAYLOAD_KEY`、`NEWMAP_CONTROL_KEY`、`NEWMAP_SEMAPHORE_KEY`）及对应命令行选项（`./NewMap --help`）。
- 段一旦创建不能原地 `realloc`；读取端必须先读取控制段的实际长度和 offsets。

## 读取流程

```cpp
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

`Deserialize` 不信任输入字节；只有完整通过容器结构和引用校验的快照才会返回。

## 实测

`odrviewer.xodr`：

- 道路 234、laneSection 708、车道 1736；
- lane links 1808、routing edges 904；
- 序列化后约 3.82 MiB；
- V2 可执行文件 `.bss` 约 12 KiB，不再包含 V1 约 1.31 GB 的固定数组。
