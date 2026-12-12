# System V 共享内存协议

> 新应用默认使用 V2 动态载荷，见 [V2 地图共享内存协议](MAP_PROTOCOL_V2.md)。本文描述保留的 V1 固定布局兼容层。

`NewMap` 为兼容既有消费者，继续在 payload key `0x678` 上发布原有 V1 字节流。V1 是本机 ABI，只支持本项目冻结的 64 位 `size_t`、32 位 `int`、IEEE-754 `double` 和当前 packed 结构；它不是跨平台文件格式。

## V1 payload 顺序

负载不增加前置 header，字段仍然紧密连续：

1. `RoadInfo roadinfo[100]`
2. `size_t route_count`
3. 按 `std::map<int,int>` 键顺序排列的 `route_count` 个 `(int key, int road_id)`
4. `Border_ponit`
5. `Lane_ponit`
6. `Reference_Line_ponit`
7. `RoadMark_ponit`
8. `lanenum`
9. `successor_id`
10. `predecessor_id`
11. `Logic_Boundary_Point`

固定区为 `1,314,379,520` bytes；实际有效长度是：

```text
1,314,379,520 + sizeof(size_t) + route_count * 2 * sizeof(int)
```

生产段会按最多 1024 个路径项预留稳定容量，但后续字段仍紧跟实际路径项，旧消费者的偏移计算不变。发布前会完成溢出、空指针、目标容量和最终偏移检查；失败时不会开始序列化。

历史应用还会在构建 V1 数据前执行固定 ABI 的安全预检。道路数、道路/车道 ID、跨 `laneSection` 的车道槽、自适应采样点、宽度段、拓扑 key/单车道前后继数量、交通设施及其 lane-validity 任一超过容量，或两个 road/lane 编码成同一拓扑 key 时，会拒绝整帧而不是截断后发布。同一侧多个 `type=border` 车道也不能装入每侧仅一个槽的旧数组。空道路集、空导航路径、多 laneSection、随 s 变化而 V1 无处存放的 road type/speed、lane speed/width/roadMark，以及无法由 V1 表示方向的反向路线也会被拒绝。`road id = 0` 和交通设施 `id = 0` 均是空槽哨兵，不能发布。OpenDRIVE 解析库和 OSI adapter 本身仍支持这些非 V1 情况。

每个请求先把输入 OpenDRIVE 复制到权限 `0600` 的私有临时快照，并在复制前后核对 inode、大小、mtime 和 ctime；解析、导航和 V1 打包全部使用同一份快照。单请求输入上限为 `512 MiB`，会在复制前及复制过程中同时检查。源文件在请求过程中被替换、增长或改写时会拒绝本帧，从而避免一帧混入两个地图世代或耗尽临时存储。

V1 仍是有损的历史格式，不等价于完整 OpenDRIVE/OSI 语义；需要无损 laneSection、方向和动态属性时应使用新版结构。导航、OSI 与 legacy V1 共享参考线方向的 `BuildLaneTopology()` 结果；旧数组不再用第二套 XML 扫描猜测车道连接。V1 缺少 laneSection/contactPoint 维度，不能无歧义转换时仍拒绝发布。

## 同步控制段

V2 控制段 key 为 `0x679`，写锁 semaphore key 为 `0x67a`，默认权限 `0600`。确有跨用户需求时可显式使用可信专用组的 `0660`；复用对象时会同时核对 uid、gid 与 mode。控制段包含 magic、协议版本、生产者 ABI 宽度、payload key/shmid、writer semaphore key/id、实际有效长度、路径数量，以及每个 section 的 offset/size。

payload、control 和 writer semaphore 是一个不可拆分的 IPC 身份。所有 fixed-key producer 必须使用完全相同的三个 key，并解析到控制段绑定的同一个 semaphore id；否则在触碰 payload 前拒绝。已有稳定控制段会在创建候选 semaphore 前预检绑定，避免错误配置消耗 semaphore set。若首个 producer 已写入 header、但尚在写锁内初始化身份，并发 preflight 会延后到写锁保护下复核，不会把合法 bootstrap 误判为损坏；若首个 producer 已崩溃， locked 复核仍会要求协调清理。fixed-key 发布不能关闭控制段；无控制模式只允许 payload 与 semaphore 不会与其他 producer 别名的 `IPC_PRIVATE` 测试/嵌入场景。

`sequence` 使用奇偶世代：

- 奇数：写入中或生产者中途退出，本帧不可用；
- 非零偶数：已提交；
- `0`：尚未发布。

升级后的 reader 推荐使用统一入口，避免漏掉 schema 检查或最终世代复核：

```cpp
newmap::ipc::SharedMemoryReadOptions options;
options.control_key = 0x679;
options.max_route_entries = 1024;
std::vector<std::uint8_t> payload;
SharedMemoryControlSnapshot snapshot;
if (!newmap::ipc::ReadCanonicalLegacyV1Payload(
        options, &payload, &snapshot))
    reject_frame();

// 只有这里返回成功后，才能解释 payload 中的字段。
```

该函数会验证控制段 header、生产者 ABI 和逐段 schema，只读映射 `snapshot.payload_shmid`，把一帧复制到调用方内存，再执行最终 sequence 检查。失败时输出缓冲区始终为空。generic schema 使用 `ReadSystemVLegacyPayload()` 时必须显式设置 `max_payload_size`；canonical 模式根据 `max_route_entries` 推导上限，防止损坏元数据触发无界分配。

需要自行实现循环时，顺序仍必须是 `BeginControlRead()` → `ValidateCanonicalLegacyV1ControlSnapshot()` → 只读复制 → `EndControlRead()`，最后一步成功后才能解释字段。`ValidateControlSnapshot()` 只验证协议、生产者 ABI 和 section 布局自洽，允许其他合法 schema；读取历史 NewMap V1 固定数组必须使用 `ValidateCanonicalLegacyV1ControlSnapshot()`，它还会逐段比对 `CanonicalLegacyV1Schema()`。仅比较总长度不足以证明各固定数组 ABI 相同。

reader 也可以在整个读取期间持有 `0x67a` semaphore。未升级、只读取 `0x678` 的旧消费者无法识别写入中的半帧；这是保持 V1 payload 完全兼容时无法从 writer 单边消除的限制。

## 生命周期和部署

- 生产者创建成功后保留三个 IPC 对象，便于消费者按固定 key 发现；正常发布不会 `IPC_RMID`。
- 偶数世代提交后即视为已经发布；若随后 `shmdt`/解锁失败，API 会返回失败但在 result 中保留 `payload_committed=true` 和三个 IPC id，且不会删除已提交的新对象。调用方应将其记录为“已发布、清理异常”，不能当作未发布重试同一业务通知。
- `PublishSystemV` 的 result 为必填输出，防止调用方在“已提交但清理失败”时只看到 `false` 而误判为完全未发布。
- 仅本次调用新建、但提交前失败的 payload/control 段会自动清理。`IPC_PRIVATE` writer semaphore 也会自动清理；固定 key semaphore 一旦初始化成功就会保留，即使后续建段失败也不会执行“解锁后删除”，从而避免等待中的 writer 与新建锁分裂成两套互斥。部署清理必须在所有 producer/consumer 停止后按已确认的 ID/key 协调执行。
- 已有对象必须由当前用户拥有、权限必须与配置一致、控制段 magic/version 必须匹配。程序不会覆盖未知协议段。
- 从旧控制协议升级到 V2，或任一 payload/control/semaphore key、id 不匹配时，必须停止全部 producer/consumer，按已核实的 ID 协调删除三个对象后整体重启。只删其中一个会被身份校验视为陈旧 IPC 集并拒绝。
- 旧 payload 太小不能在线扩容；应让生产者和消费者协调停机，确认 key 后再由 owner 删除旧段并重启。
- writer lock 有超时，避免生产者在未初始化的零值 semaphore 上永久阻塞。System V 没有原子化的“创建并初始化 semaphore”操作：若首个 producer 恰在 `semget(IPC_EXCL)` 后、`SETVAL` 前被 `SIGKILL`，会遗留零值锁；若在新 control 创建后、header/身份绑定完成前退出，也会遗留不可验证控制段。两种 bootstrap 故障都必须先停全部参与方，再按准确 ID 清理整组 IPC；程序不会猜测所有者已经死亡后自动删除共享状态。
- 测试/嵌入场景使用 `IPC_PRIVATE` 时，实际参与发布的 key 必须全部为 private，并且必须传入 result 以取得并最终删除返回的 IPC id；启用控制段时是三个 key，关闭控制段时只校验 payload 与 semaphore，未使用的 control key 会被忽略。
- 使用固定 key 时，payload 与 control 必须不同；semaphore 属于独立 IPC 命名空间。默认分别为 `0x678`、`0x679`、`0x67a`。

当前固定 payload 约 `1.224 GiB`；历史应用还在进程内保留一套同量级全局数组，完整写帧峰值触碰内存约 `2.45 GiB`，另加解析器和临时对象。部署主机必须相应提高 System V `shmmax`/`shmall` 与进程内存限制。本仓库的 IPC 集成测试使用 `IPC_PRIVATE` 或测试专用临时 key，只创建几十字节到数 KiB 的段，不访问生产 key；因此它覆盖协议和跨进程一致性，但不能替代目标机上的 1.224 GiB 容量验收。

UDP 完成通知仍不携带 control `sequence`。消费者必须以控制段世代为真值，不能把 UDP 包本身当成某一帧的提交证明。
