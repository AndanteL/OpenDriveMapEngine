#include "SharedMemoryTransport.h"
#include "LegacyMapData.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <signal.h>
#include <sys/ipc.h>
#include <sys/sem.h>
#include <sys/shm.h>
#include <sys/wait.h>
#include <unistd.h>

namespace
{

void Require(const bool condition, const char* expression, const int line)
{
    if (condition)
        return;
    std::ostringstream message;
    message << "requirement failed at line " << line << ": " << expression;
    throw std::runtime_error(message.str());
}

#define REQUIRE(expression) Require(static_cast<bool>(expression), #expression, __LINE__)

std::size_t SectionIndex(const newmap::ipc::LegacySection section)
{
    return static_cast<std::size_t>(section);
}

template<typename T>
T Read(const std::vector<std::uint8_t>& bytes, const std::size_t offset)
{
    T value{};
    REQUIRE(offset + sizeof(value) <= bytes.size());
    std::memcpy(&value, bytes.data() + offset, sizeof(value));
    return value;
}

template<typename T>
T ReadShared(const void* bytes, const std::uint64_t offset)
{
    T value{};
    std::memcpy(&value, static_cast<const std::uint8_t*>(bytes) + offset, sizeof(value));
    return value;
}

newmap::ipc::LegacyPayloadView SmallPayload(const std::map<int, int>* route,
                                            const std::uint32_t* road,
                                            const std::uint16_t* border,
                                            const std::uint8_t* tail)
{
    newmap::ipc::LegacyPayloadView payload;
    payload.road_info = {road, sizeof(*road)};
    payload.route = route;
    payload.border_points = {border, sizeof(*border)};
    payload.lane_points = {"L", 1};
    payload.reference_line_points = {"R", 1};
    payload.road_mark_points = {"M", 1};
    payload.lane_numbers = {"N", 1};
    payload.successor_ids = {"S", 1};
    payload.predecessor_ids = {"P", 1};
    payload.logical_boundary_points = {tail, sizeof(*tail)};
    return payload;
}

class UniqueIpcKeys
{
public:
    UniqueIpcKeys()
    {
        for (int attempt = 0; attempt < 16; ++attempt)
        {
            char path[] = "/tmp/newmap-ipc-test-XXXXXX";
            const int fd = mkstemp(path);
            if (fd < 0)
                throw std::runtime_error(std::string("mkstemp failed: ") + std::strerror(errno));
            if (close(fd) != 0)
            {
                unlink(path);
                throw std::runtime_error(std::string("close temporary key file failed: ") + std::strerror(errno));
            }

            const key_t candidate_payload = ftok(path, 'P');
            const key_t candidate_control = ftok(path, 'C');
            const key_t candidate_semaphore = ftok(path, 'S');
            const bool keys_valid = candidate_payload != static_cast<key_t>(-1) &&
                                    candidate_control != static_cast<key_t>(-1) &&
                                    candidate_semaphore != static_cast<key_t>(-1) &&
                                    candidate_payload != candidate_control &&
                                    candidate_payload != candidate_semaphore &&
                                    candidate_control != candidate_semaphore;
            errno = 0;
            const bool payload_unused = keys_valid && shmget(candidate_payload, 1, 0) == -1 && errno == ENOENT;
            errno = 0;
            const bool control_unused = keys_valid && shmget(candidate_control, 1, 0) == -1 && errno == ENOENT;
            errno = 0;
            const bool semaphore_unused = keys_valid && semget(candidate_semaphore, 1, 0) == -1 && errno == ENOENT;
            if (keys_valid && payload_unused && control_unused && semaphore_unused)
            {
                path_ = path;
                payload_key = candidate_payload;
                control_key = candidate_control;
                semaphore_key = candidate_semaphore;
                return;
            }
            unlink(path);
        }
        throw std::runtime_error("could not allocate collision-free System V test keys");
    }

    ~UniqueIpcKeys()
    {
        if (payload_id >= 0)
            shmctl(payload_id, IPC_RMID, nullptr);
        if (control_id >= 0)
            shmctl(control_id, IPC_RMID, nullptr);
        if (semaphore_id >= 0)
            semctl(semaphore_id, 0, IPC_RMID);
        if (!path_.empty())
            unlink(path_.c_str());
    }

    key_t payload_key = IPC_PRIVATE;
    key_t control_key = IPC_PRIVATE;
    key_t semaphore_key = IPC_PRIVATE;
    int payload_id = -1;
    int control_id = -1;
    int semaphore_id = -1;

private:
    std::string path_;
};

class PublishedIpcOwner
{
public:
    explicit PublishedIpcOwner(const newmap::ipc::SharedMemoryPublishResult& result) : result_(result) {}
    ~PublishedIpcOwner() { Reset(); }

    bool Reset()
    {
        bool success = true;
        if (result_.payload_shmid >= 0)
            success = shmctl(result_.payload_shmid, IPC_RMID, nullptr) == 0 && success;
        if (result_.control_shmid >= 0)
            success = shmctl(result_.control_shmid, IPC_RMID, nullptr) == 0 && success;
        if (result_.semaphore_id >= 0)
            success = semctl(result_.semaphore_id, 0, IPC_RMID) == 0 && success;
        result_ = newmap::ipc::SharedMemoryPublishResult{};
        return success;
    }

private:
    newmap::ipc::SharedMemoryPublishResult result_;
};

class ChildProcessOwner
{
public:
    explicit ChildProcessOwner(const pid_t pid) : pid_(pid) {}
    ~ChildProcessOwner()
    {
        if (pid_ > 0)
        {
            kill(pid_, SIGKILL);
            int ignored = 0;
            while (waitpid(pid_, &ignored, 0) == -1 && errno == EINTR)
            {
            }
        }
    }

    bool Wait(int* status)
    {
        if (pid_ <= 0 || status == nullptr)
            return false;
        pid_t waited = -1;
        do
        {
            waited = waitpid(pid_, status, 0);
        } while (waited == -1 && errno == EINTR);
        if (waited != pid_)
            return false;
        pid_ = -1;
        return true;
    }

private:
    pid_t pid_ = -1;
};

} // namespace

int RunTests()
{
    const std::map<int, int> route{{0, 11}, {1, 22}, {2, 33}, {3, 44}, {4, 55}, {5, 66}};
    const std::uint32_t road = UINT32_C(0x11223344);
    const std::uint16_t border = UINT16_C(0x5566);
    const std::uint8_t tail = UINT8_C(0x77);
    const newmap::ipc::LegacyPayloadView payload = SmallPayload(&route, &road, &border, &tail);

    newmap::ipc::LegacyPayloadLayout layout;
    std::string error;
    REQUIRE(newmap::ipc::ComputeLegacyPayloadLayout(payload, &layout, &error));
    const newmap::ipc::LegacyPayloadSchema payload_schema =
        newmap::ipc::LegacyPayloadSchemaOf(payload);
    const newmap::ipc::LegacyPayloadSchema canonical_schema =
        newmap::ipc::CanonicalLegacyV1Schema();
    std::uint64_t canonical_fixed_bytes = 0;
    for (std::size_t index = 0; index < newmap::ipc::kLegacySectionCount; ++index)
        canonical_fixed_bytes += canonical_schema.sizes[index];
    REQUIRE(canonical_fixed_bytes ==
            kLegacyFixedPayloadBytes + sizeof(std::size_t));
    REQUIRE(layout.route_count == 6);
    REQUIRE(layout.offsets[SectionIndex(newmap::ipc::LegacySection::RoadInfo)] == 0);
    REQUIRE(layout.offsets[SectionIndex(newmap::ipc::LegacySection::RouteCount)] == sizeof(road));
    REQUIRE(layout.sizes[SectionIndex(newmap::ipc::LegacySection::RouteEntries)] == route.size() * 2 * sizeof(int));
    REQUIRE(!newmap::ipc::ComputeLegacyPayloadLayout(payload, nullptr, &error));

    std::vector<std::uint8_t> bytes(layout.total_size + 16, UINT8_C(0xcd));
    REQUIRE(newmap::ipc::SerializeLegacyPayload(payload, bytes.data(), layout.total_size, nullptr, &error));
    REQUIRE(Read<std::uint32_t>(bytes, 0) == road);
    const std::size_t count_offset = layout.offsets[SectionIndex(newmap::ipc::LegacySection::RouteCount)];
    REQUIRE(Read<std::size_t>(bytes, count_offset) == route.size());
    std::size_t entry_offset = layout.offsets[SectionIndex(newmap::ipc::LegacySection::RouteEntries)];
    for (const auto& entry : route)
    {
        REQUIRE(Read<int>(bytes, entry_offset) == entry.first);
        entry_offset += sizeof(int);
        REQUIRE(Read<int>(bytes, entry_offset) == entry.second);
        entry_offset += sizeof(int);
    }
    REQUIRE(Read<std::uint16_t>(bytes, layout.offsets[SectionIndex(newmap::ipc::LegacySection::BorderPoints)]) == border);
    REQUIRE(bytes[layout.total_size - 1] == tail);
    for (std::size_t index = layout.total_size; index < bytes.size(); ++index)
        REQUIRE(bytes[index] == UINT8_C(0xcd));

    std::vector<std::uint8_t> too_small(layout.total_size, UINT8_C(0xaa));
    REQUIRE(!newmap::ipc::SerializeLegacyPayload(payload, too_small.data(), layout.total_size - 1, nullptr, &error));
    for (const std::uint8_t value : too_small)
        REQUIRE(value == UINT8_C(0xaa));

    newmap::ipc::LegacyPayloadView invalid = payload;
    invalid.lane_points = {nullptr, 1};
    REQUIRE(!newmap::ipc::ComputeLegacyPayloadLayout(invalid, &layout, &error));

    invalid = payload;
    invalid.road_info = {&road, std::numeric_limits<std::size_t>::max()};
    REQUIRE(!newmap::ipc::ComputeLegacyPayloadLayout(invalid, &layout, &error));

    const std::map<int, int> empty_route;
    const newmap::ipc::LegacyPayloadView empty_payload = SmallPayload(&empty_route, &road, &border, &tail);
    newmap::ipc::LegacyPayloadLayout empty_layout;
    REQUIRE(newmap::ipc::ComputeLegacyPayloadLayout(empty_payload, &empty_layout, &error));
    REQUIRE(empty_layout.route_count == 0);
    REQUIRE(empty_layout.sizes[SectionIndex(newmap::ipc::LegacySection::RouteEntries)] == 0);
    std::vector<std::uint8_t> empty_bytes(empty_layout.total_size, 0);
    REQUIRE(newmap::ipc::SerializeLegacyPayload(empty_payload,
                                               empty_bytes.data(),
                                               empty_bytes.size(),
                                               nullptr,
                                               &error));
    REQUIRE(Read<std::size_t>(empty_bytes,
                             empty_layout.offsets[SectionIndex(newmap::ipc::LegacySection::RouteCount)]) == 0);
    REQUIRE(!newmap::ipc::SerializeLegacyPayload(empty_payload, nullptr, empty_layout.total_size, nullptr, &error));

    newmap::ipc::SharedMemoryControlBlock control;
    newmap::ipc::InitializeControlBlock(&control);
    newmap::ipc::SharedMemoryControlSnapshot snapshot;
    std::uint64_t token = 0;
    REQUIRE(!newmap::ipc::BeginControlRead(&control, &snapshot, &token));
    const std::uint64_t odd = newmap::ipc::BeginControlWrite(&control);
    REQUIRE((odd & 1U) != 0U);
    REQUIRE(!newmap::ipc::BeginControlRead(&control, &snapshot, &token));
    REQUIRE(newmap::ipc::ComputeLegacyPayloadLayout(payload, &layout, &error));
    newmap::ipc::CommitControlWrite(&control, odd, 123, layout);
    REQUIRE(newmap::ipc::BeginControlRead(&control, &snapshot, &token));
    REQUIRE(snapshot.payload_shmid == 123);
    REQUIRE(snapshot.payload_size == layout.total_size);
    REQUIRE(snapshot.route_count == route.size());
    REQUIRE(newmap::ipc::EndControlRead(&control, token));
    (void)newmap::ipc::BeginControlWrite(&control);
    REQUIRE(!newmap::ipc::EndControlRead(&control, token));
    REQUIRE(newmap::ipc::BeginControlWrite(nullptr) == 0);
    newmap::ipc::CommitControlWrite(nullptr, 1, 0, layout);
    newmap::ipc::InitializeControlBlock(&control);
    control.sequence = std::numeric_limits<std::uint64_t>::max() - 1U;
    const std::uint64_t wrapped_odd = newmap::ipc::BeginControlWrite(&control);
    REQUIRE(wrapped_odd == 1);
    newmap::ipc::CommitControlWrite(&control, wrapped_odd, 321, layout);
    REQUIRE(control.sequence == 2);

    // Stress the control seqlock in-process as well as through System V. Every
    // accepted snapshot must contain fields from one committed generation.
    newmap::ipc::InitializeControlBlock(&control);
    std::atomic<bool> writer_done{false};
    std::thread writer([&] {
        for (std::size_t iteration = 1; iteration <= 20000; ++iteration)
        {
            newmap::ipc::LegacyPayloadLayout current{};
            current.route_count = iteration;
            current.total_size = iteration + 1000;
            current.offsets.fill(iteration + 2000);
            current.sizes.fill(iteration + 3000);
            const std::uint64_t current_odd = newmap::ipc::BeginControlWrite(&control);
            newmap::ipc::CommitControlWrite(&control, current_odd, 123, current);
            if ((iteration % 64) == 0)
                std::this_thread::yield();
        }
        writer_done.store(true, std::memory_order_release);
    });
    std::size_t accepted_snapshots = 0;
    bool snapshots_consistent = true;
    while (!writer_done.load(std::memory_order_acquire))
    {
        if (newmap::ipc::BeginControlRead(&control, &snapshot, &token))
        {
            const bool stable = newmap::ipc::EndControlRead(&control, token);
            if (stable)
            {
                snapshots_consistent = snapshots_consistent &&
                                       snapshot.payload_size == snapshot.route_count + 1000 &&
                                       snapshot.offsets[0] == snapshot.route_count + 2000 &&
                                       snapshot.sizes[0] == snapshot.route_count + 3000;
                ++accepted_snapshots;
            }
        }
    }
    writer.join();
    REQUIRE(snapshots_consistent);
    REQUIRE(newmap::ipc::BeginControlRead(&control, &snapshot, &token));
    REQUIRE(newmap::ipc::EndControlRead(&control, token));
    REQUIRE(snapshot.payload_size == snapshot.route_count + 1000);
    ++accepted_snapshots;
    REQUIRE(accepted_snapshots > 0);

    newmap::ipc::SharedMemoryPublishOptions options;
    options.payload_key = IPC_PRIVATE;
    options.control_key = IPC_PRIVATE;
    options.semaphore_key = IPC_PRIVATE;
    options.permissions = 0600;
    newmap::ipc::SharedMemoryPublishResult publish_result;
    newmap::ipc::SharedMemoryPublishResult failure_result;
    const bool private_publish_succeeded =
        newmap::ipc::PublishSystemV(payload, options, &publish_result, &error);
    PublishedIpcOwner private_owner(publish_result);
    REQUIRE(private_publish_succeeded);
    REQUIRE(publish_result.payload_committed);
    REQUIRE(publish_result.cleanup_complete);
    REQUIRE(publish_result.payload_size == layout.total_size);
    REQUIRE(publish_result.payload_capacity ==
           layout.total_size - layout.sizes[SectionIndex(newmap::ipc::LegacySection::RouteEntries)] +
               options.max_route_entries * 2 * sizeof(int));

    void* published = shmat(publish_result.payload_shmid, nullptr, SHM_RDONLY);
    REQUIRE(published != reinterpret_cast<void*>(-1));
    REQUIRE(std::memcmp(published, bytes.data(), layout.total_size) == 0);
    REQUIRE(shmdt(published) == 0);

    const void* published_control = shmat(publish_result.control_shmid, nullptr, SHM_RDONLY);
    REQUIRE(published_control != reinterpret_cast<void*>(-1));
    const auto* control_view = static_cast<const newmap::ipc::SharedMemoryControlBlock*>(published_control);
    REQUIRE(newmap::ipc::BeginControlRead(control_view, &snapshot, &token));
    REQUIRE(snapshot.payload_shmid == publish_result.payload_shmid);
    REQUIRE(snapshot.writer_semaphore_key == IPC_PRIVATE);
    REQUIRE(snapshot.writer_semaphore_id == publish_result.semaphore_id);
    REQUIRE(snapshot.payload_key == IPC_PRIVATE);
    REQUIRE(newmap::ipc::EndControlRead(control_view, token));
    REQUIRE(newmap::ipc::ValidateControlSnapshot(snapshot, &error));
    REQUIRE(newmap::ipc::ValidateControlSnapshotAgainstSchema(
        snapshot, payload_schema, &error));
    REQUIRE(!newmap::ipc::ValidateCanonicalLegacyV1ControlSnapshot(
        snapshot, &error));

    const auto canonical_layout = [&route, &canonical_schema](
        newmap::ipc::LegacyPayloadSchema sizes,
        newmap::ipc::SharedMemoryControlSnapshot base) {
        std::uint64_t offset = 0;
        for (std::size_t index = 0; index < newmap::ipc::kLegacySectionCount;
             ++index)
        {
            if (index == SectionIndex(newmap::ipc::LegacySection::RouteEntries))
                sizes.sizes[index] = route.size() * 2 * sizeof(int);
            base.offsets[index] = offset;
            base.sizes[index] = sizes.sizes[index];
            offset += sizes.sizes[index];
        }
        base.payload_size = offset;
        return base;
    };
    const newmap::ipc::SharedMemoryControlSnapshot canonical_snapshot =
        canonical_layout(canonical_schema, snapshot);
    UniqueIpcKeys canonical_owner;
    canonical_owner.payload_id = shmget(
        IPC_PRIVATE, static_cast<std::size_t>(canonical_snapshot.payload_size),
        IPC_CREAT | IPC_EXCL | 0600);
    if (canonical_owner.payload_id >= 0)
    {
        newmap::ipc::SharedMemoryControlSnapshot valid_canonical_snapshot =
            canonical_snapshot;
        valid_canonical_snapshot.payload_shmid = canonical_owner.payload_id;
        REQUIRE(newmap::ipc::ValidateCanonicalLegacyV1ControlSnapshot(
            valid_canonical_snapshot, &error));
    }
    else
    {
        // The frozen V1 layout is about 1.3GB. Some macOS hosts have a lower
        // System V segment limit; the small-schema positive case above still
        // exercises the same section-by-section validation algorithm.
        REQUIRE(errno == EINVAL || errno == ENOMEM || errno == ENOSPC);
        std::cout << "canonical V1 positive IPC case skipped: host segment limit\n";
    }
    newmap::ipc::LegacyPayloadSchema incompatible_schema = payload_schema;
    ++incompatible_schema.sizes[
        SectionIndex(newmap::ipc::LegacySection::RoadInfo)];
    REQUIRE(!newmap::ipc::ValidateControlSnapshotAgainstSchema(
        snapshot, incompatible_schema, &error));

    newmap::ipc::SharedMemoryControlSnapshot corrupted = snapshot;
    ++corrupted.offsets[SectionIndex(newmap::ipc::LegacySection::LanePoints)];
    REQUIRE(!newmap::ipc::ValidateControlSnapshot(corrupted, &error));
    corrupted = snapshot;
    ++corrupted.route_count;
    REQUIRE(!newmap::ipc::ValidateControlSnapshot(corrupted, &error));
    corrupted = snapshot;
    corrupted.producer_int_bytes = 8;
    REQUIRE(!newmap::ipc::ValidateControlSnapshot(corrupted, &error));
    corrupted = snapshot;
    corrupted.writer_semaphore_id = -1;
    REQUIRE(!newmap::ipc::ValidateControlSnapshot(corrupted, &error));
    REQUIRE(shmdt(published_control) == 0);

    REQUIRE(private_owner.Reset());
    REQUIRE(!newmap::ipc::ValidateControlSnapshot(snapshot, &error));

    options.max_route_entries = route.size() - 1;
    REQUIRE(!newmap::ipc::PublishSystemV(payload, options, &failure_result, &error));
    REQUIRE(error.find("exceeding configured maximum") != std::string::npos);
    options.max_route_entries = 1024;
    options.permissions = 0666;
    REQUIRE(!newmap::ipc::PublishSystemV(payload, options, &failure_result, &error));
    REQUIRE(error.find("must be 0600") != std::string::npos);
    options.permissions = 0600;
    options.control_key = 0x679;
    REQUIRE(!newmap::ipc::PublishSystemV(payload, options, &publish_result, &error));
    REQUIRE(error.find("either all be fixed") != std::string::npos);

    // When the optional control segment is disabled, its key is deliberately
    // ignored. Only the payload and its writer semaphore participate in this
    // publication and therefore need matching private/fixed lifetimes.
    options.publish_control = false;
    newmap::ipc::SharedMemoryPublishResult no_control_result;
    const bool no_control_succeeded =
        newmap::ipc::PublishSystemV(payload, options, &no_control_result, &error);
    PublishedIpcOwner no_control_owner(no_control_result);
    REQUIRE(no_control_succeeded);
    REQUIRE(no_control_result.payload_committed);
    REQUIRE(no_control_result.cleanup_complete);
    REQUIRE(no_control_result.control_shmid == -1);
    REQUIRE(no_control_owner.Reset());

    options.publish_control = true;
    options.control_key = IPC_PRIVATE;
    REQUIRE(!newmap::ipc::PublishSystemV(payload, options, nullptr, &error));
    REQUIRE(error.find("requires a result object") != std::string::npos);

    {
        UniqueIpcKeys keys;
        newmap::ipc::SharedMemoryPublishOptions colliding_keys;
        colliding_keys.payload_key = static_cast<int>(keys.payload_key);
        colliding_keys.control_key = static_cast<int>(keys.payload_key);
        colliding_keys.semaphore_key = static_cast<int>(keys.semaphore_key);
        REQUIRE(!newmap::ipc::PublishSystemV(payload, colliding_keys,
                                             &failure_result, &error));
        REQUIRE(error.find("must be distinct") != std::string::npos);
    }

    // A persistent payload segment is sized for the configured route maximum,
    // so publishing a longer route later reuses the same ids safely.
    {
        UniqueIpcKeys keys;
        newmap::ipc::SharedMemoryPublishOptions persistent;
        persistent.payload_key = static_cast<int>(keys.payload_key);
        persistent.control_key = static_cast<int>(keys.control_key);
        persistent.semaphore_key = static_cast<int>(keys.semaphore_key);
        persistent.permissions = 0600;
        persistent.max_route_entries = 8;

        const std::map<int, int> short_route{{0, 9}};
        const newmap::ipc::LegacyPayloadView short_payload = SmallPayload(&short_route, &road, &border, &tail);
        newmap::ipc::SharedMemoryPublishResult first;
        REQUIRE(newmap::ipc::PublishSystemV(short_payload, persistent, &first, &error));
        keys.payload_id = first.payload_shmid;
        keys.control_id = first.control_shmid;
        keys.semaphore_id = first.semaphore_id;
        REQUIRE(first.committed_sequence == 2);
        REQUIRE(first.payload_committed);
        REQUIRE(first.cleanup_complete);

        newmap::ipc::SharedMemoryPublishResult second;
        REQUIRE(newmap::ipc::PublishSystemV(payload, persistent, &second, &error));
        REQUIRE(second.payload_shmid == first.payload_shmid);
        REQUIRE(second.control_shmid == first.control_shmid);
        REQUIRE(second.semaphore_id == first.semaphore_id);
        REQUIRE(second.payload_capacity == first.payload_capacity);
        REQUIRE(second.committed_sequence == 4);

        newmap::ipc::SharedMemoryReadOptions read_options;
        read_options.control_key = static_cast<int>(keys.control_key);
        read_options.max_payload_size = second.payload_size;
        std::vector<std::uint8_t> read_bytes;
        newmap::ipc::SharedMemoryControlSnapshot read_snapshot;
        REQUIRE(newmap::ipc::ReadSystemVLegacyPayload(
            payload_schema, read_options, &read_bytes, &read_snapshot, &error));
        REQUIRE(read_snapshot.payload_shmid == second.payload_shmid);
        REQUIRE(read_snapshot.sequence == second.committed_sequence);
        REQUIRE(read_bytes.size() == layout.total_size);
        REQUIRE(std::memcmp(read_bytes.data(), bytes.data(),
                            layout.total_size) == 0);

        read_options.max_payload_size = second.payload_size - 1;
        REQUIRE(!newmap::ipc::ReadSystemVLegacyPayload(
            payload_schema, read_options, &read_bytes, &read_snapshot, &error));
        REQUIRE(read_bytes.empty());
        REQUIRE(error.find("read limit") != std::string::npos);
        read_options.max_payload_size = second.payload_size;
        newmap::ipc::LegacyPayloadSchema wrong_read_schema = payload_schema;
        ++wrong_read_schema.sizes[SectionIndex(
            newmap::ipc::LegacySection::RoadInfo)];
        REQUIRE(!newmap::ipc::ReadSystemVLegacyPayload(
            wrong_read_schema, read_options, &read_bytes, &read_snapshot,
            &error));
        REQUIRE(read_bytes.empty());
        REQUIRE(!newmap::ipc::ReadSystemVLegacyPayload(
            payload_schema, read_options, nullptr, &read_snapshot, &error));
        read_options.max_attempts = 0;
        REQUIRE(!newmap::ipc::ReadSystemVLegacyPayload(
            payload_schema, read_options, &read_bytes, &read_snapshot,
            &error));

        // The canonical wrapper computes its bound before validating the
        // schema; a small noncanonical fixture must still fail without any
        // large allocation or payload interpretation.
        read_options.max_attempts = 1;
        read_options.max_payload_size = 0;
        REQUIRE(!newmap::ipc::ReadCanonicalLegacyV1Payload(
            read_options, &read_bytes, &read_snapshot, &error));
        REQUIRE(read_bytes.empty());

        UniqueIpcKeys missing_control;
        read_options.control_key =
            static_cast<int>(missing_control.control_key);
        read_options.max_payload_size = second.payload_size;
        REQUIRE(!newmap::ipc::ReadSystemVLegacyPayload(
            payload_schema, read_options, &read_bytes, &read_snapshot,
            &error));
        REQUIRE(read_bytes.empty());

        UniqueIpcKeys unpublished;
        unpublished.control_id = shmget(
            unpublished.control_key,
            sizeof(newmap::ipc::SharedMemoryControlBlock),
            IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(unpublished.control_id >= 0);
        void* unpublished_raw = shmat(unpublished.control_id, nullptr, 0);
        REQUIRE(unpublished_raw != reinterpret_cast<void*>(-1));
        newmap::ipc::InitializeControlBlock(
            static_cast<newmap::ipc::SharedMemoryControlBlock*>(
                unpublished_raw));
        REQUIRE(shmdt(unpublished_raw) == 0);
        read_options.control_key =
            static_cast<int>(unpublished.control_key);
        read_options.max_attempts = 1;
        REQUIRE(!newmap::ipc::ReadSystemVLegacyPayload(
            payload_schema, read_options, &read_bytes, &read_snapshot,
            &error));
        REQUIRE(error.find("stable published generation") !=
                std::string::npos);
        REQUIRE(read_bytes.empty());

        // A differently configured lock must not be able to touch this
        // payload/control pair. Seqlocks require serialized writers.
        UniqueIpcKeys alternate;
        newmap::ipc::SharedMemoryPublishOptions wrong_lock = persistent;
        wrong_lock.semaphore_key =
            static_cast<int>(alternate.semaphore_key);
        newmap::ipc::SharedMemoryPublishResult rejected;
        REQUIRE(!newmap::ipc::PublishSystemV(payload, wrong_lock,
                                             &rejected, &error));
        REQUIRE(error.find("bound to writer semaphore") !=
                std::string::npos);
        errno = 0;
        REQUIRE(semget(alternate.semaphore_key, 1, 0) == -1);
        REQUIRE(errno == ENOENT);

        // A controlled fixed payload cannot be downgraded to an unversioned
        // in-place write under an old even sequence.
        newmap::ipc::SharedMemoryPublishOptions no_control = persistent;
        no_control.publish_control = false;
        REQUIRE(!newmap::ipc::PublishSystemV(payload, no_control,
                                             &rejected, &error));
        REQUIRE(error.find("fixed-key shared-memory publication requires") !=
                std::string::npos);

        // The payload key is part of the same immutable IPC identity.
        newmap::ipc::SharedMemoryPublishOptions wrong_payload = persistent;
        wrong_payload.payload_key = static_cast<int>(alternate.payload_key);
        REQUIRE(!newmap::ipc::PublishSystemV(payload, wrong_payload,
                                             &rejected, &error));
        REQUIRE(error.find("payload key is") != std::string::npos);

        // Reusing the key for a newly created payload segment must not make a
        // stable control generation silently switch to another shmid.
        REQUIRE(shmctl(keys.payload_id, IPC_RMID, nullptr) == 0);
        keys.payload_id = shmget(keys.payload_key, first.payload_capacity,
                                 IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.payload_id >= 0);
        REQUIRE(keys.payload_id != first.payload_shmid);
        REQUIRE(!newmap::ipc::PublishSystemV(payload, persistent,
                                             &rejected, &error));
        REQUIRE(error.find("stable control generation names payload shmid") !=
                std::string::npos);
    }

    // Exercise the protocol across real processes. The reader accepts a frame
    // only when both sequence checks match, and every accepted payload must be
    // one complete writer generation rather than a mixture of A and B.
    {
        UniqueIpcKeys keys;
        newmap::ipc::SharedMemoryPublishOptions persistent;
        persistent.payload_key = static_cast<int>(keys.payload_key);
        persistent.control_key = static_cast<int>(keys.control_key);
        persistent.semaphore_key = static_cast<int>(keys.semaphore_key);
        persistent.permissions = 0600;
        persistent.max_route_entries = 8;
        persistent.writer_lock_timeout_ms = 1000;

        const std::map<int, int> route_a{{0, 101}, {1, 102}};
        const std::map<int, int> route_b{{0, 201}, {1, 202}};
        const std::uint32_t road_a = UINT32_C(0xaaaaaaaa);
        const std::uint32_t road_b = UINT32_C(0xbbbbbbbb);
        const std::uint16_t border_a = UINT16_C(0xaaaa);
        const std::uint16_t border_b = UINT16_C(0xbbbb);
        const std::uint8_t tail_a = UINT8_C(0xa1);
        const std::uint8_t tail_b = UINT8_C(0xb1);
        const newmap::ipc::LegacyPayloadView payload_a =
            SmallPayload(&route_a, &road_a, &border_a, &tail_a);
        const newmap::ipc::LegacyPayloadView payload_b =
            SmallPayload(&route_b, &road_b, &border_b, &tail_b);

        newmap::ipc::SharedMemoryPublishResult initial;
        REQUIRE(newmap::ipc::PublishSystemV(payload_a, persistent, &initial, &error));
        keys.payload_id = initial.payload_shmid;
        keys.control_id = initial.control_shmid;
        keys.semaphore_id = initial.semaphore_id;

        const void* shared_payload = shmat(initial.payload_shmid, nullptr, SHM_RDONLY);
        const void* shared_control = shmat(initial.control_shmid, nullptr, SHM_RDONLY);
        REQUIRE(shared_payload != reinterpret_cast<void*>(-1));
        REQUIRE(shared_control != reinterpret_cast<void*>(-1));
        const auto* control_reader =
            static_cast<const newmap::ipc::SharedMemoryControlBlock*>(shared_control);

        const pid_t child = fork();
        REQUIRE(child >= 0);
        if (child == 0)
        {
            for (int iteration = 0; iteration < 200; ++iteration)
            {
                newmap::ipc::SharedMemoryPublishResult child_result;
                std::string child_error;
                const newmap::ipc::LegacyPayloadView& current =
                    (iteration & 1) == 0 ? payload_b : payload_a;
                if (!newmap::ipc::PublishSystemV(current, persistent,
                                                 &child_result, &child_error))
                    _exit(10);
                usleep(250);
            }
            _exit(0);
        }

        bool child_done = false;
        bool frames_consistent = true;
        std::size_t stable_frames = 0;
        std::uint64_t latest_sequence = 0;
        int child_status = 0;
        while (!child_done)
        {
            newmap::ipc::SharedMemoryControlSnapshot current;
            std::uint64_t current_token = 0;
            if (newmap::ipc::BeginControlRead(control_reader, &current, &current_token) &&
                newmap::ipc::ValidateControlSnapshot(current, nullptr))
            {
                const std::uint32_t observed_road = ReadShared<std::uint32_t>(
                    shared_payload, current.offsets[SectionIndex(newmap::ipc::LegacySection::RoadInfo)]);
                const std::uint16_t observed_border = ReadShared<std::uint16_t>(
                    shared_payload, current.offsets[SectionIndex(newmap::ipc::LegacySection::BorderPoints)]);
                const std::uint8_t observed_tail = ReadShared<std::uint8_t>(
                    shared_payload, current.offsets[SectionIndex(newmap::ipc::LegacySection::LogicalBoundaryPoints)]);
                const std::uint64_t route_offset =
                    current.offsets[SectionIndex(newmap::ipc::LegacySection::RouteEntries)];
                const int first_key = ReadShared<int>(shared_payload, route_offset);
                const int first_value = ReadShared<int>(shared_payload, route_offset + sizeof(int));
                const int second_key = ReadShared<int>(shared_payload, route_offset + 2 * sizeof(int));
                const int second_value = ReadShared<int>(shared_payload, route_offset + 3 * sizeof(int));
                if (newmap::ipc::EndControlRead(control_reader, current_token))
                {
                    const bool frame_a = observed_road == road_a && observed_border == border_a &&
                                         observed_tail == tail_a && first_key == 0 && first_value == 101 &&
                                         second_key == 1 && second_value == 102;
                    const bool frame_b = observed_road == road_b && observed_border == border_b &&
                                         observed_tail == tail_b && first_key == 0 && first_value == 201 &&
                                         second_key == 1 && second_value == 202;
                    frames_consistent = frames_consistent && (frame_a || frame_b);
                    ++stable_frames;
                    latest_sequence = std::max(latest_sequence, current.sequence);
                }
            }

            const pid_t waited = waitpid(child, &child_status, WNOHANG);
            if (waited == child)
                child_done = true;
            else if (waited == -1 && errno != EINTR)
            {
                frames_consistent = false;
                child_done = true;
            }
            else
                std::this_thread::yield();
        }

        REQUIRE(WIFEXITED(child_status));
        REQUIRE(WEXITSTATUS(child_status) == 0);
        REQUIRE(frames_consistent);
        REQUIRE(stable_frames > 0);
        REQUIRE(latest_sequence > initial.committed_sequence);
        REQUIRE(shmdt(shared_control) == 0);
        REQUIRE(shmdt(shared_payload) == 0);
    }

    // If a producer dies while holding the writer lock and after marking the
    // control sequence odd, SEM_UNDO must release the lock and the next writer
    // must recover the abandoned sequence and publish a stable generation.
    {
        UniqueIpcKeys keys;
        newmap::ipc::SharedMemoryPublishOptions persistent;
        persistent.payload_key = static_cast<int>(keys.payload_key);
        persistent.control_key = static_cast<int>(keys.control_key);
        persistent.semaphore_key = static_cast<int>(keys.semaphore_key);
        persistent.permissions = 0600;
        persistent.max_route_entries = 8;
        persistent.writer_lock_timeout_ms = 1000;

        const std::map<int, int> recovery_route{{0, 301}, {1, 302}};
        const std::uint32_t recovery_road = UINT32_C(0xcccccccc);
        const std::uint16_t recovery_border = UINT16_C(0xcccc);
        const std::uint8_t recovery_tail = UINT8_C(0xc1);
        const newmap::ipc::LegacyPayloadView recovery_payload =
            SmallPayload(&recovery_route, &recovery_road, &recovery_border, &recovery_tail);

        newmap::ipc::SharedMemoryPublishResult initial;
        REQUIRE(newmap::ipc::PublishSystemV(recovery_payload, persistent, &initial, &error));
        keys.payload_id = initial.payload_shmid;
        keys.control_id = initial.control_shmid;
        keys.semaphore_id = initial.semaphore_id;
        REQUIRE(initial.committed_sequence == 2);

        int ready_pipe[2] = {-1, -1};
        REQUIRE(pipe(ready_pipe) == 0);
        const pid_t child = fork();
        REQUIRE(child >= 0);
        if (child == 0)
        {
            close(ready_pipe[0]);
            const int semaphore_id = semget(keys.semaphore_key, 1, 0);
            if (semaphore_id < 0)
                _exit(20);
            struct sembuf lock_operation{};
            lock_operation.sem_num = 0;
            lock_operation.sem_op = -1;
            lock_operation.sem_flg = SEM_UNDO;
            if (semop(semaphore_id, &lock_operation, 1) != 0)
                _exit(21);
            void* child_control = shmat(initial.control_shmid, nullptr, 0);
            if (child_control == reinterpret_cast<void*>(-1))
                _exit(22);
            const std::uint64_t abandoned = newmap::ipc::BeginControlWrite(
                static_cast<newmap::ipc::SharedMemoryControlBlock*>(child_control));
            if ((abandoned & 1U) == 0U)
                _exit(23);
            const char ready = 'R';
            if (write(ready_pipe[1], &ready, 1) != 1)
                _exit(24);
            for (;;)
                pause();
        }

        ChildProcessOwner child_owner(child);
        close(ready_pipe[1]);
        char ready = 0;
        ssize_t ready_bytes = -1;
        do
        {
            ready_bytes = read(ready_pipe[0], &ready, 1);
        } while (ready_bytes == -1 && errno == EINTR);
        close(ready_pipe[0]);
        REQUIRE(ready_bytes == 1);
        REQUIRE(ready == 'R');
        REQUIRE(kill(child, SIGKILL) == 0);
        int child_status = 0;
        REQUIRE(child_owner.Wait(&child_status));
        REQUIRE(WIFSIGNALED(child_status));
        REQUIRE(WTERMSIG(child_status) == SIGKILL);
        REQUIRE(semctl(initial.semaphore_id, 0, GETVAL) == 1);

        newmap::ipc::SharedMemoryPublishResult recovered;
        REQUIRE(newmap::ipc::PublishSystemV(recovery_payload, persistent, &recovered, &error));
        REQUIRE(recovered.payload_shmid == initial.payload_shmid);
        REQUIRE(recovered.control_shmid == initial.control_shmid);
        REQUIRE(recovered.semaphore_id == initial.semaphore_id);
        REQUIRE(recovered.committed_sequence == 6);

        const void* recovered_control = shmat(recovered.control_shmid, nullptr, SHM_RDONLY);
        REQUIRE(recovered_control != reinterpret_cast<void*>(-1));
        const auto* recovered_view =
            static_cast<const newmap::ipc::SharedMemoryControlBlock*>(recovered_control);
        newmap::ipc::SharedMemoryControlSnapshot recovered_snapshot;
        std::uint64_t recovered_token = 0;
        REQUIRE(newmap::ipc::BeginControlRead(recovered_view, &recovered_snapshot,
                                             &recovered_token));
        REQUIRE(newmap::ipc::ValidateControlSnapshot(recovered_snapshot, &error));
        REQUIRE(newmap::ipc::EndControlRead(recovered_view, recovered_token));
        REQUIRE(shmdt(recovered_control) == 0);
    }

    // Existing undersized payloads are diagnosed and are not silently removed.
    {
        UniqueIpcKeys keys;
        keys.payload_id = shmget(keys.payload_key, 4, IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.payload_id >= 0);
        newmap::ipc::SharedMemoryPublishOptions undersized;
        undersized.payload_key = static_cast<int>(keys.payload_key);
        undersized.control_key = static_cast<int>(keys.control_key);
        undersized.semaphore_key = static_cast<int>(keys.semaphore_key);
        undersized.permissions = 0600;
        undersized.max_route_entries = 8;
        REQUIRE(!newmap::ipc::PublishSystemV(payload, undersized,
                                             &failure_result, &error));
        REQUIRE(error.find("smaller than required") != std::string::npos);
        struct shmid_ds status{};
        REQUIRE(shmctl(keys.payload_id, IPC_STAT, &status) == 0);

        // Once initialized, a fixed-key writer lock must survive later setup
        // failure. Releasing and deleting it here can split mutual exclusion:
        // a waiting writer may acquire the old id while another creates a new
        // semaphore for the same key.
        keys.semaphore_id = semget(keys.semaphore_key, 1, 0);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, GETVAL) == 1);
    }

    // Existing IPC objects with broader or otherwise different permissions
    // are not silently reused, even when they are owned by this process.
    {
        UniqueIpcKeys keys;
        keys.payload_id = shmget(keys.payload_key, 4096, IPC_CREAT | IPC_EXCL | 0640);
        REQUIRE(keys.payload_id >= 0);
        newmap::ipc::SharedMemoryPublishOptions mismatched_mode;
        mismatched_mode.payload_key = static_cast<int>(keys.payload_key);
        mismatched_mode.control_key = static_cast<int>(keys.control_key);
        mismatched_mode.semaphore_key = static_cast<int>(keys.semaphore_key);
        mismatched_mode.permissions = 0600;
        mismatched_mode.max_route_entries = 8;
        REQUIRE(!newmap::ipc::PublishSystemV(payload, mismatched_mode,
                                             &failure_result, &error));
        REQUIRE(error.find("permissions 0640") != std::string::npos);
        keys.semaphore_id = semget(keys.semaphore_key, 1, 0);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, GETVAL) == 1);
    }
    {
        UniqueIpcKeys keys;
        keys.semaphore_id = semget(keys.semaphore_key, 1, IPC_CREAT | IPC_EXCL | 0640);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, SETVAL, 1) == 0);
        newmap::ipc::SharedMemoryPublishOptions mismatched_mode;
        mismatched_mode.payload_key = static_cast<int>(keys.payload_key);
        mismatched_mode.control_key = static_cast<int>(keys.control_key);
        mismatched_mode.semaphore_key = static_cast<int>(keys.semaphore_key);
        mismatched_mode.permissions = 0600;
        REQUIRE(!newmap::ipc::PublishSystemV(payload, mismatched_mode,
                                             &failure_result, &error));
        REQUIRE(error.find("permissions 0640") != std::string::npos);
    }

    // A stale semaphore at zero must time out instead of hanging the producer.
    {
        UniqueIpcKeys keys;
        keys.semaphore_id = semget(keys.semaphore_key, 1, IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, SETVAL, 0) == 0);
        newmap::ipc::SharedMemoryPublishOptions blocked;
        blocked.payload_key = static_cast<int>(keys.payload_key);
        blocked.control_key = static_cast<int>(keys.control_key);
        blocked.semaphore_key = static_cast<int>(keys.semaphore_key);
        blocked.permissions = 0600;
        blocked.writer_lock_timeout_ms = 20;
        REQUIRE(!newmap::ipc::PublishSystemV(payload, blocked,
                                             &failure_result, &error));
        REQUIRE(error.find("timed out") != std::string::npos);
    }

    // Reusing a non-binary or multi-member semaphore would permit concurrent
    // writers, so both collision shapes must be rejected.
    {
        UniqueIpcKeys keys;
        keys.semaphore_id = semget(keys.semaphore_key, 1, IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, SETVAL, 2) == 0);
        newmap::ipc::SharedMemoryPublishOptions invalid_lock;
        invalid_lock.payload_key = static_cast<int>(keys.payload_key);
        invalid_lock.control_key = static_cast<int>(keys.control_key);
        invalid_lock.semaphore_key = static_cast<int>(keys.semaphore_key);
        REQUIRE(!newmap::ipc::PublishSystemV(payload, invalid_lock,
                                             &failure_result, &error));
        REQUIRE(error.find("binary writer lock") != std::string::npos);
    }
    {
        UniqueIpcKeys keys;
        keys.semaphore_id = semget(keys.semaphore_key, 2, IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, SETVAL, 1) == 0);
        newmap::ipc::SharedMemoryPublishOptions invalid_lock;
        invalid_lock.payload_key = static_cast<int>(keys.payload_key);
        invalid_lock.control_key = static_cast<int>(keys.control_key);
        invalid_lock.semaphore_key = static_cast<int>(keys.semaphore_key);
        REQUIRE(!newmap::ipc::PublishSystemV(payload, invalid_lock,
                                             &failure_result, &error));
        REQUIRE(error.find("with 2 members") != std::string::npos);
    }

    // A second producer may attach after the first producer initialized the
    // control header but before it published the IPC identity. The preflight
    // must wait for the writer lock and revalidate, not reject this valid
    // bootstrap state as a corrupted segment.
    {
        UniqueIpcKeys keys;
        keys.semaphore_id = semget(keys.semaphore_key, 1,
                                   IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.semaphore_id >= 0);
        REQUIRE(semctl(keys.semaphore_id, 0, SETVAL, 0) == 0);
        keys.control_id = shmget(keys.control_key,
                                 sizeof(newmap::ipc::SharedMemoryControlBlock),
                                 IPC_CREAT | IPC_EXCL | 0600);
        REQUIRE(keys.control_id >= 0);
        void* raw_control = shmat(keys.control_id, nullptr, 0);
        REQUIRE(raw_control != reinterpret_cast<void*>(-1));
        auto* control =
            static_cast<newmap::ipc::SharedMemoryControlBlock*>(raw_control);
        newmap::ipc::InitializeControlBlock(control);

        int ready_pipe[2] = {-1, -1};
        int result_pipe[2] = {-1, -1};
        REQUIRE(pipe(ready_pipe) == 0);
        REQUIRE(pipe(result_pipe) == 0);
        const pid_t child = fork();
        REQUIRE(child >= 0);
        if (child == 0)
        {
            close(ready_pipe[0]);
            close(result_pipe[0]);
            const char ready = 'R';
            if (write(ready_pipe[1], &ready, 1) != 1)
                _exit(30);
            newmap::ipc::SharedMemoryPublishOptions options;
            options.payload_key = static_cast<int>(keys.payload_key);
            options.control_key = static_cast<int>(keys.control_key);
            options.semaphore_key = static_cast<int>(keys.semaphore_key);
            options.permissions = 0600;
            options.writer_lock_timeout_ms = 2000;
            newmap::ipc::SharedMemoryPublishResult result;
            std::string child_error;
            const bool succeeded = newmap::ipc::PublishSystemV(
                payload, options, &result, &child_error);
            struct ChildResult
            {
                bool succeeded;
                newmap::ipc::SharedMemoryPublishResult result;
            } child_result{succeeded, result};
            const bool written =
                write(result_pipe[1], &child_result, sizeof(child_result)) ==
                static_cast<ssize_t>(sizeof(child_result));
            _exit(written ? 0 : 31);
        }

        ChildProcessOwner child_owner(child);
        close(ready_pipe[1]);
        close(result_pipe[1]);
        char ready = 0;
        REQUIRE(read(ready_pipe[0], &ready, 1) == 1);
        REQUIRE(ready == 'R');
        close(ready_pipe[0]);
        usleep(50000);
        control->writer_semaphore_key =
            static_cast<std::int32_t>(keys.semaphore_key);
        control->writer_semaphore_id = keys.semaphore_id;
        control->payload_key = static_cast<std::int32_t>(keys.payload_key);
        REQUIRE(semctl(keys.semaphore_id, 0, SETVAL, 1) == 0);
        REQUIRE(shmdt(raw_control) == 0);

        struct ChildResult
        {
            bool succeeded;
            newmap::ipc::SharedMemoryPublishResult result;
        } child_result{};
        std::size_t received = 0;
        while (received < sizeof(child_result))
        {
            const ssize_t count = read(
                result_pipe[0],
                reinterpret_cast<char*>(&child_result) + received,
                sizeof(child_result) - received);
            if (count < 0 && errno == EINTR)
                continue;
            REQUIRE(count > 0);
            received += static_cast<std::size_t>(count);
        }
        close(result_pipe[0]);
        int child_status = 0;
        REQUIRE(child_owner.Wait(&child_status));
        REQUIRE(WIFEXITED(child_status));
        REQUIRE(WEXITSTATUS(child_status) == 0);
        REQUIRE(child_result.succeeded);
        REQUIRE(child_result.result.payload_committed);
        REQUIRE(child_result.result.cleanup_complete);
        REQUIRE(child_result.result.committed_sequence == 2);
        keys.payload_id = child_result.result.payload_shmid;
    }

    std::cout << "shared_memory_transport_test: OK\n";
    return 0;
}

int main()
{
    try
    {
        return RunTests();
    }
    catch (const std::exception& exception)
    {
        std::cerr << "shared_memory_transport_test: " << exception.what() << '\n';
        return 1;
    }
}
