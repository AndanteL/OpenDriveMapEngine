#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

namespace newmap
{
namespace ipc
{

// The legacy payload is an ABI, not a portable file format. Freeze the
// assumptions that its existing readers already make instead of silently
// producing a different byte stream on another target.
static_assert(sizeof(int) == 4, "legacy shared-memory ABI requires a 32-bit int");
static_assert(sizeof(std::size_t) == 8, "legacy shared-memory ABI requires a 64-bit size_t");
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559,
              "legacy shared-memory ABI requires IEEE-754 binary64 doubles");

struct ConstBuffer
{
    const void* data = nullptr;
    std::size_t size = 0;
};

template<typename T>
ConstBuffer BufferOf(const T& value)
{
    static_assert(std::is_trivially_copyable<T>::value, "shared-memory fields must be trivially copyable");
    return {static_cast<const void*>(&value), sizeof(value)};
}

enum class LegacySection : std::size_t
{
    RoadInfo = 0,
    RouteCount,
    RouteEntries,
    BorderPoints,
    LanePoints,
    ReferenceLinePoints,
    RoadMarkPoints,
    LaneNumbers,
    SuccessorIds,
    PredecessorIds,
    LogicalBoundaryPoints,
    Count
};

constexpr std::size_t kLegacySectionCount = static_cast<std::size_t>(LegacySection::Count);

struct LegacyPayloadView
{
    // Every referenced buffer and the route map must remain alive and immutable
    // for the complete ComputeLegacyPayloadLayout/SerializeLegacyPayload or
    // PublishSystemV call. Concurrent mutation of std::map is undefined
    // behavior and cannot be made safe by output bounds checks.
    ConstBuffer road_info;
    const std::map<int, int>* route = nullptr;
    ConstBuffer border_points;
    ConstBuffer lane_points;
    ConstBuffer reference_line_points;
    ConstBuffer road_mark_points;
    ConstBuffer lane_numbers;
    ConstBuffer successor_ids;
    ConstBuffer predecessor_ids;
    ConstBuffer logical_boundary_points;
};

struct LegacyPayloadLayout
{
    std::size_t total_size = 0;
    std::size_t route_count = 0;
    std::array<std::size_t, kLegacySectionCount> offsets{};
    std::array<std::size_t, kLegacySectionCount> sizes{};
};

// Fixed section widths expected by a particular legacy consumer ABI. Route
// entries are intentionally variable and are validated from route_count.
struct LegacyPayloadSchema
{
    std::array<std::uint64_t, kLegacySectionCount> sizes{};
};

LegacyPayloadSchema LegacyPayloadSchemaOf(const LegacyPayloadView& payload);

// Exact fixed-section widths of the historical NewMap V1 payload. Prefer the
// dedicated validator below when consuming this ABI; the generic validator
// intentionally accepts other section schemas that are internally coherent.
LegacyPayloadSchema CanonicalLegacyV1Schema();

bool ComputeLegacyPayloadLayout(const LegacyPayloadView& payload,
                                LegacyPayloadLayout* layout,
                                std::string* error = nullptr);

// The destination is modified only after the complete layout, all input spans,
// and destination capacity have been validated.
bool SerializeLegacyPayload(const LegacyPayloadView& payload,
                            void* destination,
                            std::size_t destination_size,
                            LegacyPayloadLayout* layout = nullptr,
                            std::string* error = nullptr);

constexpr std::uint64_t kSharedMemoryControlMagic = UINT64_C(0x4e45574d41503200); // "NEWMAP2\0"
constexpr std::uint32_t kSharedMemoryControlVersion = 2;

// Stored in a separate, small System V segment. Existing legacy consumers can
// continue reading the payload key directly; updated consumers should use the
// odd/even sequence as a seqlock and the published offsets instead of assuming
// producer-specific sizeof values.
struct alignas(8) SharedMemoryControlBlock
{
    std::uint64_t magic = 0;
    std::uint32_t version = 0;
    std::uint32_t control_size = 0;
    std::uint64_t sequence = 0; // odd: write in progress, even: stable
    std::int32_t payload_shmid = -1;
    std::uint32_t producer_pid = 0;
    // Bind every producer of this payload/control pair to the same actual
    // System V writer lock. A key alone is insufficient after an operator
    // deletes and recreates a semaphore while stale segments remain.
    std::int32_t writer_semaphore_key = 0;
    std::int32_t writer_semaphore_id = -1;
    std::int32_t payload_key = 0;
    std::uint64_t payload_size = 0;
    std::uint64_t route_count = 0;
    std::uint8_t producer_size_t_bytes = 0;
    std::uint8_t producer_int_bytes = 0;
    std::uint8_t producer_little_endian = 0;
    std::uint8_t reserved[5]{};
    std::array<std::uint64_t, kLegacySectionCount> offsets{};
    std::array<std::uint64_t, kLegacySectionCount> sizes{};
};

static_assert(std::is_standard_layout<SharedMemoryControlBlock>::value,
              "shared-memory control block must have a stable standard layout");
static_assert(std::is_trivially_copyable<SharedMemoryControlBlock>::value,
              "shared-memory control block must be trivially copyable");
static_assert(sizeof(SharedMemoryControlBlock) == 248,
              "shared-memory control block ABI changed; bump its protocol version intentionally");

struct SharedMemoryControlSnapshot
{
    std::uint64_t sequence = 0;
    std::int32_t payload_shmid = -1;
    std::uint32_t producer_pid = 0;
    std::int32_t writer_semaphore_key = 0;
    std::int32_t writer_semaphore_id = -1;
    std::int32_t payload_key = 0;
    std::uint64_t payload_size = 0;
    std::uint64_t route_count = 0;
    std::uint8_t producer_size_t_bytes = 0;
    std::uint8_t producer_int_bytes = 0;
    bool producer_little_endian = false;
    std::array<std::uint64_t, kLegacySectionCount> offsets{};
    std::array<std::uint64_t, kLegacySectionCount> sizes{};
};

void InitializeControlBlock(SharedMemoryControlBlock* control);
std::uint64_t BeginControlWrite(SharedMemoryControlBlock* control);
void CommitControlWrite(SharedMemoryControlBlock* control,
                        std::uint64_t odd_sequence,
                        int payload_shmid,
                        const LegacyPayloadLayout& layout);
bool BeginControlRead(const SharedMemoryControlBlock* control,
                      SharedMemoryControlSnapshot* snapshot,
                      std::uint64_t* sequence_token);
bool EndControlRead(const SharedMemoryControlBlock* control, std::uint64_t sequence_token);
bool ValidateControlSnapshot(const SharedMemoryControlSnapshot& snapshot,
                             std::string* error = nullptr);
bool ValidateControlSnapshotAgainstSchema(
    const SharedMemoryControlSnapshot& snapshot,
    const LegacyPayloadSchema& expected_schema,
    std::string* error = nullptr);
bool ValidateCanonicalLegacyV1ControlSnapshot(
    const SharedMemoryControlSnapshot& snapshot,
    std::string* error = nullptr);

struct SharedMemoryReadOptions
{
    int control_key = 0x679;
    // Required for generic schemas to bound allocation before copying. The
    // canonical wrapper derives it from max_route_entries when left at zero.
    std::size_t max_payload_size = 0;
    std::size_t max_route_entries = 1024;
    std::uint32_t max_attempts = 100;
};

// Copies one stable generation into memory owned by the caller. The function
// validates the control protocol and expected fixed-section schema, attaches
// the payload read-only, and performs the final sequence check before return.
// destination is cleared on every failure.
bool ReadSystemVLegacyPayload(
    const LegacyPayloadSchema& expected_schema,
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot = nullptr,
    std::string* error = nullptr);

bool ReadCanonicalLegacyV1Payload(
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot = nullptr,
    std::string* error = nullptr);

// Reads one stable generation of an arbitrary V2 payload. Unlike the legacy
// reader it does not require a fixed section schema; the caller parses and
// validates the returned bytes with MapSnapshotV2::Deserialize.
bool ReadSystemVBlobPayload(
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot = nullptr,
    std::string* error = nullptr);

struct SharedMemoryPublishOptions
{
    int payload_key = 0x678;
    int control_key = 0x679;
    int semaphore_key = 0x67a;
    int permissions = 0600;
    // The segment capacity remains stable while the serialized sections still
    // follow the actual route count. This avoids an EINVAL failure when a later
    // route is longer than the first route published into the persistent key.
    std::size_t max_route_entries = 1024;
    // Optional high-water mark for variable V2 payloads. The segment can be
    // reused for later payloads up to this capacity without an in-place resize.
    std::size_t minimum_payload_capacity = 0;
    std::uint32_t writer_lock_timeout_ms = 60000;
    // Fixed-key publication must keep the control segment enabled; otherwise
    // a V2 reader can accept bytes being rewritten under an old even sequence.
    // Control-less mode is restricted to isolated IPC_PRIVATE test/embedding
    // publications whose segment cannot alias a controlled payload.
    bool publish_control = true;
};

struct SharedMemoryPublishResult
{
    int payload_shmid = -1;
    int control_shmid = -1;
    int semaphore_id = -1;
    std::size_t payload_size = 0;
    std::size_t payload_capacity = 0;
    std::uint64_t committed_sequence = 0;
    // A cleanup error can happen after the even control generation is already
    // visible. These flags let callers distinguish "not published" from
    // "published, but detach/unlock needs operator attention".
    bool payload_committed = false;
    bool cleanup_complete = false;
};

bool PublishSystemV(const LegacyPayloadView& payload,
                    const SharedMemoryPublishOptions& options,
                    // Required so a post-commit cleanup failure can always be
                    // distinguished from a publication that never committed.
                    SharedMemoryPublishResult* result,
                    std::string* error = nullptr);

} // namespace ipc
} // namespace newmap
