#include "SharedMemoryTransport.h"

#include "LegacyMapData.h"

#include <cerrno>
#include <chrono>
#include <ctime>
#include <cstring>
#include <exception>
#include <limits>
#include <sstream>

#include <sys/ipc.h>
#include <sys/sem.h>
#include <sys/shm.h>
#include <sys/types.h>
#include <unistd.h>

namespace newmap
{
namespace ipc
{
namespace
{

static_assert(__atomic_always_lock_free(sizeof(std::uint64_t), nullptr),
              "cross-process control sequence requires lock-free 64-bit atomics");

std::size_t Index(const LegacySection section)
{
    return static_cast<std::size_t>(section);
}

void SetError(std::string* error, const std::string& message)
{
    if (error != nullptr)
        *error = message;
}

bool CheckedAdd(const std::size_t lhs, const std::size_t rhs, std::size_t* result)
{
    if (rhs > std::numeric_limits<std::size_t>::max() - lhs)
        return false;
    *result = lhs + rhs;
    return true;
}

bool CheckedMultiply(const std::size_t lhs, const std::size_t rhs, std::size_t* result)
{
    if (lhs != 0 && rhs > std::numeric_limits<std::size_t>::max() / lhs)
        return false;
    *result = lhs * rhs;
    return true;
}

bool IsValidBuffer(const ConstBuffer& buffer)
{
    return buffer.size == 0 || buffer.data != nullptr;
}

std::uint64_t AtomicLoadSequence(const std::uint64_t* value)
{
    return __atomic_load_n(value, __ATOMIC_SEQ_CST);
}

void AtomicStoreSequence(std::uint64_t* destination, const std::uint64_t value)
{
    __atomic_store_n(destination, value, __ATOMIC_SEQ_CST);
}

void FullMemoryFence()
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}

template<typename T>
T AtomicLoadField(const T* value)
{
    static_assert(std::is_integral<T>::value, "control fields must be integral");
    return __atomic_load_n(value, __ATOMIC_RELAXED);
}

template<typename T>
void AtomicStoreField(T* destination, const T value)
{
    static_assert(std::is_integral<T>::value, "control fields must be integral");
    __atomic_store_n(destination, value, __ATOMIC_RELAXED);
}

class Attachment
{
public:
    Attachment() = default;
    ~Attachment()
    {
        if (pointer_ != nullptr && pointer_ != reinterpret_cast<void*>(-1))
            shmdt(pointer_);
    }

    bool Attach(const int shmid, std::string* error)
    {
        return AttachImpl(shmid, 0, error);
    }

    bool AttachReadOnly(const int shmid, std::string* error)
    {
        return AttachImpl(shmid, SHM_RDONLY, error);
    }

private:
    bool AttachImpl(const int shmid, const int flags, std::string* error)
    {
        pointer_ = shmat(shmid, nullptr, flags);
        if (pointer_ == reinterpret_cast<void*>(-1))
        {
            SetError(error, std::string("shmat failed: ") + std::strerror(errno));
            return false;
        }
        return true;
    }

public:
    void* get() const { return pointer_; }

    bool Detach(std::string* error)
    {
        if (pointer_ == nullptr || pointer_ == reinterpret_cast<void*>(-1))
            return true;
        if (shmdt(pointer_) == -1)
        {
            SetError(error, std::string("shmdt failed: ") + std::strerror(errno));
            return false;
        }
        pointer_ = nullptr;
        return true;
    }

private:
    void* pointer_ = nullptr;
};

union SemaphoreArgument
{
    int value;
    struct semid_ds* buffer;
    unsigned short* array;
};

class SemaphoreLock
{
public:
    ~SemaphoreLock()
    {
        if (locked_)
            Release(nullptr);
        // A fixed-key semaphore becomes discoverable as soon as semget()
        // succeeds. Never release and then remove such an initialized lock on
        // a later publication failure: another writer could acquire the old
        // id in that window while a third writer creates a replacement id for
        // the same key, splitting mutual exclusion. IPC_PRIVATE cannot be
        // discovered by an unrelated producer and remains safe to clean up.
        if (created_ && remove_on_failure_ && !preserve_ && semaphore_id_ >= 0)
            semctl(semaphore_id_, 0, IPC_RMID);
    }

    bool Acquire(const int key,
                 const int permissions,
                 const std::uint32_t timeout_ms,
                 std::string* error)
    {
        remove_on_failure_ = key == IPC_PRIVATE;
        errno = 0;
        semaphore_id_ = semget(static_cast<key_t>(key), 1, IPC_CREAT | IPC_EXCL | permissions);
        if (semaphore_id_ >= 0)
        {
            created_ = true;
            SemaphoreArgument argument{};
            argument.value = 1;
            if (semctl(semaphore_id_, 0, SETVAL, argument) == -1)
            {
                SetError(error, std::string("semctl(SETVAL) failed: ") + std::strerror(errno));
                semctl(semaphore_id_, 0, IPC_RMID);
                semaphore_id_ = -1;
                created_ = false;
                return false;
            }
        }
        else if (errno == EEXIST)
        {
            semaphore_id_ = semget(static_cast<key_t>(key), 1, permissions);
            if (semaphore_id_ == -1)
            {
                SetError(error, std::string("semget existing writer lock failed: ") + std::strerror(errno));
                return false;
            }

            struct semid_ds status{};
            SemaphoreArgument argument{};
            argument.buffer = &status;
            if (semctl(semaphore_id_, 0, IPC_STAT, argument) == -1)
            {
                SetError(error, std::string("semctl(IPC_STAT) failed: ") + std::strerror(errno));
                return false;
            }
            const int actual_permissions = static_cast<int>(status.sem_perm.mode & 0777);
            const bool group_mismatch = permissions == 0660 && status.sem_perm.gid != getegid();
            if (status.sem_nsems != 1 || status.sem_perm.uid != geteuid() || group_mismatch ||
                actual_permissions != permissions)
            {
                std::ostringstream message;
                message << "refusing existing semaphore with " << status.sem_nsems
                        << " members, owned by uid/gid " << status.sem_perm.uid << "/" << status.sem_perm.gid
                        << " with permissions 0" << std::oct << actual_permissions
                        << "; expected one member, current uid"
                        << (permissions == 0660 ? "/gid" : "") << " and 0" << permissions;
                SetError(error, message.str());
                return false;
            }
            const int value = semctl(semaphore_id_, 0, GETVAL);
            if (value < 0)
            {
                SetError(error, std::string("semctl(GETVAL) failed: ") + std::strerror(errno));
                return false;
            }
            if (value > 1)
            {
                std::ostringstream message;
                message << "refusing existing semaphore with value " << value << "; expected a binary writer lock (0 or 1)";
                SetError(error, message.str());
                return false;
            }
        }
        else
        {
            SetError(error, std::string("semget writer lock failed: ") + std::strerror(errno));
            return false;
        }

        struct sembuf operation{};
        operation.sem_num = 0;
        operation.sem_op = -1;
        operation.sem_flg = static_cast<short>(SEM_UNDO | IPC_NOWAIT);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (semop(semaphore_id_, &operation, 1) == -1)
        {
            if (errno == EINTR)
                continue;
            if (errno == EAGAIN && std::chrono::steady_clock::now() < deadline)
            {
                struct timespec pause{};
                pause.tv_nsec = 10 * 1000 * 1000;
                nanosleep(&pause, nullptr);
                continue;
            }
            if (errno == EAGAIN)
            {
                std::ostringstream message;
                message << "timed out after " << timeout_ms
                        << " ms waiting for the shared-memory writer lock; a producer may have died before initializing it";
                SetError(error, message.str());
                return false;
            }
            SetError(error, std::string("semop writer lock failed: ") + std::strerror(errno));
            return false;
        }
        locked_ = true;
        return true;
    }

    bool Release(std::string* error)
    {
        if (!locked_)
            return true;
        struct sembuf operation{};
        operation.sem_num = 0;
        operation.sem_op = 1;
        operation.sem_flg = SEM_UNDO;
        while (semop(semaphore_id_, &operation, 1) == -1)
        {
            if (errno == EINTR)
                continue;
            SetError(error, std::string("semop writer unlock failed: ") + std::strerror(errno));
            return false;
        }
        locked_ = false;
        return true;
    }

    int id() const { return semaphore_id_; }
    void Preserve() { preserve_ = true; }

private:
    int semaphore_id_ = -1;
    bool locked_ = false;
    bool created_ = false;
    bool preserve_ = false;
    bool remove_on_failure_ = false;
};

class SharedMemorySegment
{
public:
    ~SharedMemorySegment()
    {
        if (created_ && !preserve_ && shmid_ >= 0)
            shmctl(shmid_, IPC_RMID, nullptr);
    }

    bool Acquire(const int key,
                 const std::size_t required_size,
                 const int permissions,
                 const char* name,
                 std::string* error)
    {
        errno = 0;
        shmid_ = shmget(static_cast<key_t>(key), required_size, IPC_CREAT | IPC_EXCL | permissions);
        if (shmid_ >= 0)
        {
            created_ = true;
        }
        else if ((errno == EEXIST || errno == EINVAL) && key != IPC_PRIVATE)
        {
            const int create_error = errno;
            shmid_ = shmget(static_cast<key_t>(key), 1, 0);
            if (shmid_ == -1)
            {
                std::ostringstream message;
                message << "shmget(" << name << ") failed for " << required_size << " bytes: "
                        << std::strerror(create_error);
                if (create_error == EINVAL)
                    message << "; no reusable segment was found and the system shmmax/shmall limit may be too low";
                SetError(error, message.str());
                return false;
            }
        }
        else
        {
            std::ostringstream message;
            message << "shmget(" << name << ") failed for " << required_size << " bytes: " << std::strerror(errno);
            if (errno == EINVAL)
                message << "; the system shmmax/shmall limit may be too low";
            SetError(error, message.str());
            return false;
        }

        struct shmid_ds status{};
        if (shmctl(shmid_, IPC_STAT, &status) == -1)
        {
            SetError(error, std::string("shmctl(IPC_STAT) failed for ") + name + ": " + std::strerror(errno));
            return false;
        }
        capacity_ = status.shm_segsz;
        if (capacity_ < required_size)
        {
            std::ostringstream message;
            message << name << " segment is " << capacity_ << " bytes, smaller than required " << required_size
                    << "; remove the stale segment during a coordinated producer/consumer restart";
            SetError(error, message.str());
            return false;
        }
        if (!created_)
        {
            const int actual_permissions = static_cast<int>(status.shm_perm.mode & 0777);
            const bool group_mismatch = permissions == 0660 && status.shm_perm.gid != getegid();
            if (status.shm_perm.uid != geteuid() || group_mismatch || actual_permissions != permissions)
            {
                std::ostringstream message;
                message << "refusing existing " << name << " segment owned by uid/gid "
                        << status.shm_perm.uid << "/" << status.shm_perm.gid
                        << " with permissions 0" << std::oct << actual_permissions
                        << "; expected current uid" << (permissions == 0660 ? "/gid" : "")
                        << " and 0" << permissions;
                SetError(error, message.str());
                return false;
            }
        }
        return true;
    }

    int id() const { return shmid_; }
    std::size_t capacity() const { return capacity_; }
    bool created() const { return created_; }
    void Preserve() { preserve_ = true; }

private:
    int shmid_ = -1;
    std::size_t capacity_ = 0;
    bool created_ = false;
    bool preserve_ = false;
};

bool IsLittleEndian()
{
    const std::uint16_t marker = 1;
    return *reinterpret_cast<const std::uint8_t*>(&marker) == 1;
}

bool PreflightExistingControlBinding(
    const SharedMemoryPublishOptions& options,
    std::string* error)
{
    if (!options.publish_control || options.control_key == IPC_PRIVATE)
        return true;

    errno = 0;
    const int control_id = shmget(static_cast<key_t>(options.control_key), 1, 0);
    if (control_id == -1)
    {
        if (errno == ENOENT)
            return true;
        SetError(error, std::string("cannot inspect existing control segment before acquiring the writer lock: ") +
                            std::strerror(errno));
        return false;
    }

    struct shmid_ds status{};
    if (shmctl(control_id, IPC_STAT, &status) == -1)
    {
        SetError(error, std::string("cannot inspect existing control segment metadata: ") +
                            std::strerror(errno));
        return false;
    }
    const int actual_permissions = static_cast<int>(status.shm_perm.mode & 0777);
    const bool group_mismatch = options.permissions == 0660 &&
                                status.shm_perm.gid != getegid();
    if (status.shm_segsz < sizeof(SharedMemoryControlBlock) ||
        status.shm_perm.uid != geteuid() || group_mismatch ||
        actual_permissions != options.permissions)
    {
        std::ostringstream message;
        message << "refusing existing control segment during binding preflight: size "
                << status.shm_segsz << ", uid/gid " << status.shm_perm.uid
                << "/" << status.shm_perm.gid << ", permissions 0" << std::oct
                << actual_permissions;
        SetError(error, message.str());
        return false;
    }

    const void* raw_control = shmat(control_id, nullptr, SHM_RDONLY);
    if (raw_control == reinterpret_cast<void*>(-1))
    {
        SetError(error, std::string("cannot attach existing control segment during binding preflight: ") +
                            std::strerror(errno));
        return false;
    }
    const auto* control =
        static_cast<const SharedMemoryControlBlock*>(raw_control);
    const std::uint64_t magic = AtomicLoadField(&control->magic);
    const std::uint32_t version = AtomicLoadField(&control->version);
    const std::uint32_t control_size = AtomicLoadField(&control->control_size);
    const std::uint64_t sequence = AtomicLoadSequence(&control->sequence);
    const std::int32_t semaphore_key =
        AtomicLoadField(&control->writer_semaphore_key);
    const std::int32_t semaphore_id =
        AtomicLoadField(&control->writer_semaphore_id);
    const std::int32_t payload_key = AtomicLoadField(&control->payload_key);
    if (shmdt(raw_control) == -1)
    {
        SetError(error, std::string("cannot detach existing control segment after binding preflight: ") +
                            std::strerror(errno));
        return false;
    }

    if (magic != kSharedMemoryControlMagic ||
        version != kSharedMemoryControlVersion ||
        control_size != sizeof(SharedMemoryControlBlock))
    {
        SetError(error,
                 "existing control segment does not contain the NewMap V2 shared-memory protocol; coordinate cleanup of the complete IPC set");
        return false;
    }
    // A producer that won control creation initializes magic/version first,
    // then publishes the immutable IPC identity while holding the writer lock.
    // A concurrent producer can observe the intervening, all-zero identity.
    // Defer this specific uninitialized state to the locked validation below;
    // the first producer will either finish its binding before unlocking, or
    // the locked check will require coordinated recovery after a crash.
    if (sequence == 0 &&
        (semaphore_key == 0 || semaphore_id < 0 || payload_key == 0) &&
        (semaphore_key == 0 ||
         semaphore_key == static_cast<std::int32_t>(options.semaphore_key)) &&
        (payload_key == 0 ||
         payload_key == static_cast<std::int32_t>(options.payload_key)))
        return true;
    if (semaphore_key != static_cast<std::int32_t>(options.semaphore_key) ||
        payload_key != static_cast<std::int32_t>(options.payload_key))
    {
        std::ostringstream message;
        message << "existing control segment is bound to writer semaphore key/id "
                << semaphore_key << "/" << semaphore_id
                << ", not configured key " << options.semaphore_key
                << "; payload key is " << payload_key
                << ", not configured key " << options.payload_key
                << "; no candidate semaphore was created";
        SetError(error, message.str());
        return false;
    }

    errno = 0;
    const int actual_semaphore_id =
        semget(static_cast<key_t>(options.semaphore_key), 1, 0);
    if (actual_semaphore_id == -1 || actual_semaphore_id != semaphore_id)
    {
        std::ostringstream message;
        message << "existing control segment is bound to writer semaphore id "
                << semaphore_id << ", but key " << options.semaphore_key;
        if (actual_semaphore_id == -1)
            message << " has no accessible semaphore (" << std::strerror(errno) << ")";
        else
            message << " currently resolves to id " << actual_semaphore_id;
        message << "; coordinate cleanup of the complete stale IPC set before restart";
        SetError(error, message.str());
        return false;
    }
    return true;
}

} // namespace

LegacyPayloadSchema LegacyPayloadSchemaOf(const LegacyPayloadView& payload)
{
    LegacyPayloadSchema schema;
    schema.sizes[Index(LegacySection::RoadInfo)] = payload.road_info.size;
    schema.sizes[Index(LegacySection::RouteCount)] = sizeof(std::size_t);
    // RouteEntries is variable and is checked against route_count instead.
    schema.sizes[Index(LegacySection::RouteEntries)] = 0;
    schema.sizes[Index(LegacySection::BorderPoints)] = payload.border_points.size;
    schema.sizes[Index(LegacySection::LanePoints)] = payload.lane_points.size;
    schema.sizes[Index(LegacySection::ReferenceLinePoints)] =
        payload.reference_line_points.size;
    schema.sizes[Index(LegacySection::RoadMarkPoints)] =
        payload.road_mark_points.size;
    schema.sizes[Index(LegacySection::LaneNumbers)] = payload.lane_numbers.size;
    schema.sizes[Index(LegacySection::SuccessorIds)] = payload.successor_ids.size;
    schema.sizes[Index(LegacySection::PredecessorIds)] =
        payload.predecessor_ids.size;
    schema.sizes[Index(LegacySection::LogicalBoundaryPoints)] =
        payload.logical_boundary_points.size;
    return schema;
}

LegacyPayloadSchema CanonicalLegacyV1Schema()
{
    LegacyPayloadSchema schema;
    schema.sizes[Index(LegacySection::RoadInfo)] = sizeof(::RoadInfo) * 100U;
    schema.sizes[Index(LegacySection::RouteCount)] = sizeof(std::size_t);
    schema.sizes[Index(LegacySection::RouteEntries)] = 0;
    schema.sizes[Index(LegacySection::BorderPoints)] = sizeof(::Ponit_3D) * 1024U * 2U * 100U;
    schema.sizes[Index(LegacySection::LanePoints)] = sizeof(::Ponit_3D) * 1024U * 20U * 100U;
    schema.sizes[Index(LegacySection::ReferenceLinePoints)] = sizeof(::Ponit_3D) * 1024U * 300U;
    schema.sizes[Index(LegacySection::RoadMarkPoints)] = sizeof(::Ponit_3D) * 1024U * 20U * 100U;
    schema.sizes[Index(LegacySection::LaneNumbers)] = sizeof(int) * 1024U * 20U;
    schema.sizes[Index(LegacySection::SuccessorIds)] = sizeof(int) * 1024U * 10240U * 10U;
    schema.sizes[Index(LegacySection::PredecessorIds)] = sizeof(int) * 1024U * 10240U * 10U;
    schema.sizes[Index(LegacySection::LogicalBoundaryPoints)] = sizeof(::Ponit_3D) * 1024U * 20U * 300U;
    return schema;
}

bool ComputeLegacyPayloadLayout(const LegacyPayloadView& payload,
                                LegacyPayloadLayout* layout,
                                std::string* error)
{
    if (error != nullptr)
        error->clear();
    if (layout == nullptr)
    {
        SetError(error, "layout output must not be null");
        return false;
    }
    *layout = LegacyPayloadLayout{};
    if (payload.route == nullptr)
    {
        SetError(error, "route map must not be null");
        return false;
    }

    const std::array<ConstBuffer, 8> buffers{{payload.road_info,
                                               payload.border_points,
                                               payload.lane_points,
                                               payload.reference_line_points,
                                               payload.road_mark_points,
                                               payload.lane_numbers,
                                               payload.successor_ids,
                                               payload.predecessor_ids}};
    for (const ConstBuffer& buffer : buffers)
    {
        if (!IsValidBuffer(buffer))
        {
            SetError(error, "non-empty shared-memory field has a null data pointer");
            return false;
        }
    }
    if (!IsValidBuffer(payload.logical_boundary_points))
    {
        SetError(error, "non-empty logical-boundary field has a null data pointer");
        return false;
    }

    LegacyPayloadLayout result;
    result.route_count = payload.route->size();
    std::size_t route_entries_size = 0;
    if (!CheckedMultiply(result.route_count, 2U * sizeof(int), &route_entries_size))
    {
        SetError(error, "route entry byte size overflows size_t");
        return false;
    }

    const std::array<std::size_t, kLegacySectionCount> section_sizes{{
        payload.road_info.size,
        sizeof(std::size_t),
        route_entries_size,
        payload.border_points.size,
        payload.lane_points.size,
        payload.reference_line_points.size,
        payload.road_mark_points.size,
        payload.lane_numbers.size,
        payload.successor_ids.size,
        payload.predecessor_ids.size,
        payload.logical_boundary_points.size,
    }};

    std::size_t offset = 0;
    for (std::size_t index = 0; index < kLegacySectionCount; ++index)
    {
        result.offsets[index] = offset;
        result.sizes[index] = section_sizes[index];
        if (!CheckedAdd(offset, section_sizes[index], &offset))
        {
            SetError(error, "legacy shared-memory payload size overflows size_t");
            return false;
        }
    }
    result.total_size = offset;
    *layout = result;
    return true;
}

bool SerializeLegacyPayload(const LegacyPayloadView& payload,
                            void* destination,
                            const std::size_t destination_size,
                            LegacyPayloadLayout* layout,
                            std::string* error)
{
    LegacyPayloadLayout computed;
    if (!ComputeLegacyPayloadLayout(payload, &computed, error))
        return false;
    if (computed.total_size != 0 && destination == nullptr)
    {
        SetError(error, "shared-memory destination must not be null");
        return false;
    }
    if (destination_size < computed.total_size)
    {
        std::ostringstream message;
        message << "shared-memory destination is " << destination_size << " bytes, but " << computed.total_size << " are required";
        SetError(error, message.str());
        return false;
    }

    char* output = static_cast<char*>(destination);
    const auto write_buffer = [&](const LegacySection section, const ConstBuffer& buffer) {
        if (buffer.size != 0)
            std::memcpy(output + computed.offsets[Index(section)], buffer.data, buffer.size);
    };

    write_buffer(LegacySection::RoadInfo, payload.road_info);
    std::memcpy(output + computed.offsets[Index(LegacySection::RouteCount)], &computed.route_count, sizeof(computed.route_count));
    std::size_t route_offset = computed.offsets[Index(LegacySection::RouteEntries)];
    const std::size_t route_end =
        route_offset + computed.sizes[Index(LegacySection::RouteEntries)];
    for (const auto& entry : *payload.route)
    {
        if (route_offset > route_end ||
            route_end - route_offset < 2U * sizeof(int))
        {
            SetError(error,
                     "route changed while it was being serialized; publication input must remain immutable");
            return false;
        }
        std::memcpy(output + route_offset, &entry.first, sizeof(entry.first));
        route_offset += sizeof(entry.first);
        std::memcpy(output + route_offset, &entry.second, sizeof(entry.second));
        route_offset += sizeof(entry.second);
    }
    if (route_offset != computed.offsets[Index(LegacySection::RouteEntries)] + computed.sizes[Index(LegacySection::RouteEntries)])
    {
        SetError(error, "route serialization ended at an unexpected offset");
        return false;
    }

    write_buffer(LegacySection::BorderPoints, payload.border_points);
    write_buffer(LegacySection::LanePoints, payload.lane_points);
    write_buffer(LegacySection::ReferenceLinePoints, payload.reference_line_points);
    write_buffer(LegacySection::RoadMarkPoints, payload.road_mark_points);
    write_buffer(LegacySection::LaneNumbers, payload.lane_numbers);
    write_buffer(LegacySection::SuccessorIds, payload.successor_ids);
    write_buffer(LegacySection::PredecessorIds, payload.predecessor_ids);
    write_buffer(LegacySection::LogicalBoundaryPoints, payload.logical_boundary_points);

    if (layout != nullptr)
        *layout = computed;
    return true;
}

void InitializeControlBlock(SharedMemoryControlBlock* control)
{
    if (control == nullptr)
        return;
    std::memset(static_cast<void*>(control), 0, sizeof(*control));
    *control = SharedMemoryControlBlock{};
    control->magic = kSharedMemoryControlMagic;
    control->version = kSharedMemoryControlVersion;
    control->control_size = static_cast<std::uint32_t>(sizeof(*control));
    control->payload_shmid = -1;
    control->writer_semaphore_id = -1;
    AtomicStoreSequence(&control->sequence, 0);
}

std::uint64_t BeginControlWrite(SharedMemoryControlBlock* control)
{
    if (control == nullptr)
        return 0;
    std::uint64_t sequence = AtomicLoadSequence(&control->sequence);
    if ((sequence & 1U) != 0U)
        ++sequence; // recover from a writer that died mid-publish
    if (sequence >= std::numeric_limits<std::uint64_t>::max() - 1U)
        sequence = 0;
    const std::uint64_t odd_sequence = sequence + 1U;
    AtomicStoreSequence(&control->sequence, odd_sequence);
    // A release/seq_cst store alone does not stop later payload stores from
    // moving before the odd marker on all targets (notably ARM64).
    FullMemoryFence();
    return odd_sequence;
}

void CommitControlWrite(SharedMemoryControlBlock* control,
                        const std::uint64_t odd_sequence,
                        const int payload_shmid,
                        const LegacyPayloadLayout& layout)
{
    if (control == nullptr || odd_sequence == 0 || (odd_sequence & 1U) == 0U)
        return;
    AtomicStoreField(&control->payload_shmid, static_cast<std::int32_t>(payload_shmid));
    AtomicStoreField(&control->producer_pid, static_cast<std::uint32_t>(getpid()));
    AtomicStoreField(&control->payload_size, static_cast<std::uint64_t>(layout.total_size));
    AtomicStoreField(&control->route_count, static_cast<std::uint64_t>(layout.route_count));
    AtomicStoreField(&control->producer_size_t_bytes, static_cast<std::uint8_t>(sizeof(std::size_t)));
    AtomicStoreField(&control->producer_int_bytes, static_cast<std::uint8_t>(sizeof(int)));
    AtomicStoreField(&control->producer_little_endian, static_cast<std::uint8_t>(IsLittleEndian() ? 1U : 0U));
    for (std::size_t index = 0; index < kLegacySectionCount; ++index)
    {
        AtomicStoreField(&control->offsets[index], static_cast<std::uint64_t>(layout.offsets[index]));
        AtomicStoreField(&control->sizes[index], static_cast<std::uint64_t>(layout.sizes[index]));
    }
    AtomicStoreSequence(&control->sequence, odd_sequence + 1U);
}

bool BeginControlRead(const SharedMemoryControlBlock* control,
                      SharedMemoryControlSnapshot* snapshot,
                      std::uint64_t* sequence_token)
{
    if (control == nullptr || snapshot == nullptr || sequence_token == nullptr)
        return false;
    const std::uint64_t before = AtomicLoadSequence(&control->sequence);
    if ((before & 1U) != 0U || before == 0 ||
        AtomicLoadField(&control->magic) != kSharedMemoryControlMagic ||
        AtomicLoadField(&control->version) != kSharedMemoryControlVersion ||
        AtomicLoadField(&control->control_size) != sizeof(*control))
        return false;

    SharedMemoryControlSnapshot value;
    value.sequence = before;
    value.payload_shmid = AtomicLoadField(&control->payload_shmid);
    value.producer_pid = AtomicLoadField(&control->producer_pid);
    value.writer_semaphore_key =
        AtomicLoadField(&control->writer_semaphore_key);
    value.writer_semaphore_id =
        AtomicLoadField(&control->writer_semaphore_id);
    value.payload_key = AtomicLoadField(&control->payload_key);
    value.payload_size = AtomicLoadField(&control->payload_size);
    value.route_count = AtomicLoadField(&control->route_count);
    value.producer_size_t_bytes = AtomicLoadField(&control->producer_size_t_bytes);
    value.producer_int_bytes = AtomicLoadField(&control->producer_int_bytes);
    value.producer_little_endian = AtomicLoadField(&control->producer_little_endian) != 0;
    for (std::size_t index = 0; index < kLegacySectionCount; ++index)
    {
        value.offsets[index] = AtomicLoadField(&control->offsets[index]);
        value.sizes[index] = AtomicLoadField(&control->sizes[index]);
    }
    FullMemoryFence();
    const std::uint64_t after = AtomicLoadSequence(&control->sequence);
    if (before != after || (after & 1U) != 0U || value.payload_shmid < 0 || value.payload_size == 0)
        return false;
    *snapshot = value;
    *sequence_token = after;
    return true;
}

bool EndControlRead(const SharedMemoryControlBlock* control, const std::uint64_t sequence_token)
{
    if (control == nullptr || sequence_token == 0 || (sequence_token & 1U) != 0U)
        return false;
    // Keep all payload reads performed by the caller before the final token
    // validation. This is the read-side half of the seqlock protocol.
    FullMemoryFence();
    return AtomicLoadSequence(&control->sequence) == sequence_token;
}

bool ValidateControlSnapshot(const SharedMemoryControlSnapshot& snapshot, std::string* error)
{
    if (error != nullptr)
        error->clear();
    if (snapshot.sequence == 0 || (snapshot.sequence & 1U) != 0U ||
        snapshot.payload_shmid < 0 || snapshot.writer_semaphore_id < 0 ||
        snapshot.payload_size == 0)
    {
        SetError(error, "control snapshot does not identify a non-empty payload segment and writer lock");
        return false;
    }
    if (snapshot.producer_size_t_bytes != sizeof(std::size_t) ||
        snapshot.producer_int_bytes != sizeof(int) ||
        snapshot.producer_little_endian != IsLittleEndian())
    {
        SetError(error, "control snapshot producer ABI does not match this reader");
        return false;
    }

    struct shmid_ds status{};
    if (shmctl(snapshot.payload_shmid, IPC_STAT, &status) == -1)
    {
        SetError(error, std::string("payload shmctl(IPC_STAT) failed: ") + std::strerror(errno));
        return false;
    }
    if (snapshot.payload_size > static_cast<std::uint64_t>(status.shm_segsz))
    {
        SetError(error, "control snapshot payload size exceeds the actual System V segment capacity");
        return false;
    }

    std::uint64_t expected_offset = 0;
    for (std::size_t index = 0; index < kLegacySectionCount; ++index)
    {
        if (expected_offset > snapshot.payload_size ||
            snapshot.offsets[index] != expected_offset ||
            snapshot.sizes[index] > snapshot.payload_size - expected_offset)
        {
            SetError(error, "control snapshot sections are not contiguous or exceed the payload size");
            return false;
        }
        expected_offset += snapshot.sizes[index];
    }
    if (expected_offset != snapshot.payload_size)
    {
        SetError(error, "control snapshot sections do not end at the published payload size");
        return false;
    }
    if (snapshot.sizes[Index(LegacySection::RouteCount)] != sizeof(std::size_t))
    {
        SetError(error, "control snapshot route-count field has an unexpected size");
        return false;
    }
    std::uint64_t expected_route_bytes = 0;
    if (snapshot.route_count > std::numeric_limits<std::uint64_t>::max() / (2U * sizeof(int)))
    {
        SetError(error, "control snapshot route byte size overflows uint64_t");
        return false;
    }
    expected_route_bytes = snapshot.route_count * 2U * sizeof(int);
    if (snapshot.sizes[Index(LegacySection::RouteEntries)] != expected_route_bytes)
    {
        SetError(error, "control snapshot route entry size does not match route_count");
        return false;
    }
    return true;
}

bool ValidateControlSnapshotAgainstSchema(
    const SharedMemoryControlSnapshot& snapshot,
    const LegacyPayloadSchema& expected_schema,
    std::string* error)
{
    if (!ValidateControlSnapshot(snapshot, error))
        return false;
    for (std::size_t index = 0; index < kLegacySectionCount; ++index)
    {
        if (index == Index(LegacySection::RouteEntries))
            continue;
        if (snapshot.sizes[index] != expected_schema.sizes[index])
        {
            std::ostringstream message;
            message << "control snapshot section " << index << " is "
                    << snapshot.sizes[index] << " bytes, but this consumer ABI expects "
                    << expected_schema.sizes[index];
            SetError(error, message.str());
            return false;
        }
    }
    return true;
}

bool ValidateCanonicalLegacyV1ControlSnapshot(
    const SharedMemoryControlSnapshot& snapshot,
    std::string* error)
{
    return ValidateControlSnapshotAgainstSchema(
        snapshot, CanonicalLegacyV1Schema(), error);
}

static bool ReadSystemVPayloadImpl(
    const LegacyPayloadSchema* expected_schema,
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot,
    std::string* error)
{
    if (destination == nullptr)
    {
        SetError(error, "shared-memory read destination must not be null");
        return false;
    }
    destination->clear();
    if (snapshot != nullptr)
        *snapshot = SharedMemoryControlSnapshot{};
    if (options.control_key == IPC_PRIVATE || options.max_attempts == 0 ||
        options.max_payload_size == 0)
    {
        SetError(error,
                 "shared-memory read requires a fixed control key, a positive payload limit and at least one attempt");
        return false;
    }

    const int control_id = shmget(static_cast<key_t>(options.control_key),
                                  sizeof(SharedMemoryControlBlock), 0);
    if (control_id < 0)
    {
        SetError(error, std::string("cannot find shared-memory control segment: ") +
                            std::strerror(errno));
        return false;
    }
    Attachment control_attachment;
    if (!control_attachment.AttachReadOnly(control_id, error))
        return false;
    const auto* control = static_cast<const SharedMemoryControlBlock*>(
        control_attachment.get());
    if (AtomicLoadField(&control->magic) != kSharedMemoryControlMagic ||
        AtomicLoadField(&control->version) != kSharedMemoryControlVersion ||
        AtomicLoadField(&control->control_size) != sizeof(SharedMemoryControlBlock))
    {
        SetError(error, "shared-memory control segment has an incompatible protocol header");
        return false;
    }

    for (std::uint32_t attempt = 0; attempt < options.max_attempts; ++attempt)
    {
        SharedMemoryControlSnapshot current;
        std::uint64_t token = 0;
        if (BeginControlRead(control, &current, &token))
        {
            if (expected_schema != nullptr &&
                !ValidateControlSnapshotAgainstSchema(current, *expected_schema,
                                                      error))
            {
                destination->clear();
                return false;
            }
            if (current.payload_size > options.max_payload_size)
            {
                SetError(error, "shared-memory payload exceeds the configured read limit");
                destination->clear();
                return false;
            }

            Attachment payload_attachment;
            if (!payload_attachment.AttachReadOnly(current.payload_shmid,
                                                   error))
            {
                destination->clear();
                return false;
            }
            try
            {
                const auto* begin = static_cast<const std::uint8_t*>(
                    payload_attachment.get());
                destination->assign(begin, begin + current.payload_size);
            }
            catch (const std::exception& exception)
            {
                destination->clear();
                SetError(error, std::string("cannot allocate shared-memory read destination: ") +
                                    exception.what());
                return false;
            }

            const bool stable = EndControlRead(control, token);
            if (!payload_attachment.Detach(error))
            {
                destination->clear();
                return false;
            }
            if (stable)
            {
                if (snapshot != nullptr)
                    *snapshot = current;
                return true;
            }
            destination->clear();
        }

        struct timespec pause{};
        pause.tv_nsec = 1000000;
        while (nanosleep(&pause, &pause) == -1 && errno == EINTR)
        {
        }
    }
    destination->clear();
    SetError(error, "shared-memory payload did not reach a stable published generation within the read attempt limit");
    return false;
}

bool ReadSystemVLegacyPayload(
    const LegacyPayloadSchema& expected_schema,
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot,
    std::string* error)
{
    return ReadSystemVPayloadImpl(&expected_schema, options, destination,
                                  snapshot, error);
}

bool ReadSystemVBlobPayload(
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot,
    std::string* error)
{
    return ReadSystemVPayloadImpl(nullptr, options, destination, snapshot, error);
}

bool ReadCanonicalLegacyV1Payload(
    const SharedMemoryReadOptions& options,
    std::vector<std::uint8_t>* destination,
    SharedMemoryControlSnapshot* snapshot,
    std::string* error)
{
    SharedMemoryReadOptions bounded = options;
    if (bounded.max_payload_size == 0)
    {
        std::size_t total = 0;
        const LegacyPayloadSchema schema = CanonicalLegacyV1Schema();
        for (const std::uint64_t size : schema.sizes)
        {
            if (size > std::numeric_limits<std::size_t>::max() ||
                !CheckedAdd(total, static_cast<std::size_t>(size), &total))
            {
                if (destination != nullptr)
                    destination->clear();
                SetError(error, "canonical V1 payload limit overflows size_t");
                return false;
            }
        }
        std::size_t route_bytes = 0;
        if (!CheckedMultiply(bounded.max_route_entries, 2U * sizeof(int),
                             &route_bytes) ||
            !CheckedAdd(total, route_bytes, &bounded.max_payload_size))
        {
            if (destination != nullptr)
                destination->clear();
            SetError(error, "canonical V1 route capacity overflows size_t");
            return false;
        }
    }
    return ReadSystemVLegacyPayload(CanonicalLegacyV1Schema(), bounded,
                                    destination, snapshot, error);
}

bool PublishSystemV(const LegacyPayloadView& payload,
                    const SharedMemoryPublishOptions& options,
                    SharedMemoryPublishResult* result,
                    std::string* error)
{
    if (result == nullptr)
    {
        SetError(error,
                 "shared-memory publication requires a result object to report commit state and IPC ids");
        return false;
    }
    *result = SharedMemoryPublishResult{};
    LegacyPayloadLayout layout;
    if (!ComputeLegacyPayloadLayout(payload, &layout, error))
        return false;
    if (layout.total_size == 0)
    {
        SetError(error, "refusing to publish an empty shared-memory payload");
        return false;
    }
    if (options.permissions != 0600 && options.permissions != 0660)
    {
        SetError(error, "System V permissions must be 0600, or 0660 for an explicitly trusted shared group");
        return false;
    }
    if (!IsLittleEndian())
    {
        SetError(error, "legacy shared-memory payload publication is supported only on little-endian systems");
        return false;
    }
    if (layout.route_count > options.max_route_entries)
    {
        std::ostringstream message;
        message << "route has " << layout.route_count << " entries, exceeding configured maximum "
                << options.max_route_entries;
        SetError(error, message.str());
        return false;
    }

    const bool payload_private = options.payload_key == IPC_PRIVATE;
    const bool control_private = options.control_key == IPC_PRIVATE;
    const bool semaphore_private = options.semaphore_key == IPC_PRIVATE;
    if (payload_private != semaphore_private ||
        (options.publish_control && payload_private != control_private))
    {
        SetError(error,
                 options.publish_control
                     ? "System V keys must either all be fixed keys or all be IPC_PRIVATE; mixed keys do not synchronize one publication"
                     : "payload and semaphore keys must either both be fixed keys or both be IPC_PRIVATE");
        return false;
    }
    if (!options.publish_control && !payload_private)
    {
        SetError(error,
                 "fixed-key shared-memory publication requires the control segment; use an isolated IPC_PRIVATE payload for control-less tests");
        return false;
    }
    if (options.publish_control && !payload_private &&
        options.payload_key == options.control_key)
    {
        SetError(error, "payload and control shared-memory keys must be distinct");
        return false;
    }
    const std::size_t route_size = layout.sizes[Index(LegacySection::RouteEntries)];
    std::size_t maximum_route_size = 0;
    std::size_t payload_capacity = 0;
    if (!CheckedMultiply(options.max_route_entries, 2U * sizeof(int), &maximum_route_size) ||
        !CheckedAdd(layout.total_size - route_size, maximum_route_size, &payload_capacity))
    {
        SetError(error, "configured shared-memory payload capacity overflows size_t");
        return false;
    }
    if (payload_capacity < options.minimum_payload_capacity)
        payload_capacity = options.minimum_payload_capacity;

    // Reject a configuration that cannot possibly own an existing stable IPC
    // set before IPC_CREAT can allocate a stray fixed-key semaphore. The same
    // immutable binding is checked again while holding the writer lock below.
    if (!PreflightExistingControlBinding(options, error))
        return false;

    SemaphoreLock writer_lock;
    if (!writer_lock.Acquire(options.semaphore_key,
                             options.permissions,
                             options.writer_lock_timeout_ms,
                             error))
        return false;

    // Acquire and bind the control segment before touching the payload. This
    // makes a differently configured writer fail before it can write under a
    // different semaphore, and also removes the old payload-before-control
    // bootstrap crash window.
    SharedMemorySegment control_segment;
    Attachment control_attachment;
    SharedMemoryControlBlock* control = nullptr;
    if (options.publish_control)
    {
        if (!control_segment.Acquire(options.control_key,
                                     sizeof(SharedMemoryControlBlock),
                                     options.permissions,
                                     "control",
                                     error) ||
            !control_attachment.Attach(control_segment.id(), error))
            return false;
        control = static_cast<SharedMemoryControlBlock*>(control_attachment.get());
        if (control_segment.created())
        {
            InitializeControlBlock(control);
            AtomicStoreField(&control->writer_semaphore_key,
                             static_cast<std::int32_t>(
                                 options.semaphore_key));
            AtomicStoreField(&control->writer_semaphore_id,
                             static_cast<std::int32_t>(writer_lock.id()));
            AtomicStoreField(&control->payload_key,
                             static_cast<std::int32_t>(options.payload_key));
        }
        else if (AtomicLoadField(&control->magic) != kSharedMemoryControlMagic ||
                 AtomicLoadField(&control->version) != kSharedMemoryControlVersion ||
                 AtomicLoadField(&control->control_size) != sizeof(SharedMemoryControlBlock))
        {
            SetError(error, "existing control segment does not contain the NewMap shared-memory protocol");
            return false;
        }
        else if (AtomicLoadField(&control->writer_semaphore_key) !=
                     static_cast<std::int32_t>(options.semaphore_key) ||
                 AtomicLoadField(&control->writer_semaphore_id) !=
                     static_cast<std::int32_t>(writer_lock.id()) ||
                 AtomicLoadField(&control->payload_key) !=
                     static_cast<std::int32_t>(options.payload_key))
        {
            std::ostringstream message;
            message << "existing control segment is bound to writer semaphore key/id "
                    << AtomicLoadField(&control->writer_semaphore_key) << "/"
                    << AtomicLoadField(&control->writer_semaphore_id)
                    << ", not configured key/id " << options.semaphore_key
                    << "/" << writer_lock.id() << "; payload key is "
                    << AtomicLoadField(&control->payload_key)
                    << ", not configured key " << options.payload_key
                    << "; coordinate cleanup of the stale IPC set before restart";
            SetError(error, message.str());
            return false;
        }
    }

    SharedMemorySegment payload_segment;
    if (!payload_segment.Acquire(options.payload_key, payload_capacity,
                                 options.permissions, "payload", error))
        return false;
    if (options.publish_control && control_segment.created() &&
        !payload_segment.created())
    {
        SetError(error,
                 "refusing to pair a new control segment with an unverified legacy payload; remove the stale payload during a coordinated restart");
        return false;
    }
    if (control != nullptr && !control_segment.created())
    {
        const std::uint64_t existing_sequence =
            AtomicLoadSequence(&control->sequence);
        const std::int32_t existing_payload_shmid =
            AtomicLoadField(&control->payload_shmid);
        if (existing_sequence != 0 && (existing_sequence & 1U) == 0U &&
            existing_payload_shmid >= 0 &&
            existing_payload_shmid != payload_segment.id())
        {
            std::ostringstream message;
            message << "existing stable control generation names payload shmid "
                    << existing_payload_shmid << ", not current shmid "
                    << payload_segment.id()
                    << "; coordinate cleanup of the stale IPC set before restart";
            SetError(error, message.str());
            return false;
        }
    }
    Attachment payload_attachment;
    if (!payload_attachment.Attach(payload_segment.id(), error))
        return false;

    const std::uint64_t odd_sequence =
        control == nullptr ? 0 : BeginControlWrite(control);

    if (!SerializeLegacyPayload(payload, payload_attachment.get(), payload_segment.capacity(), &layout, error))
        return false; // an odd control sequence intentionally marks the payload invalid

    if (control != nullptr)
        CommitControlWrite(control, odd_sequence, payload_segment.id(), layout);

    const std::uint64_t committed_sequence = control == nullptr ? 0 : odd_sequence + 1U;
    // Once the even generation is visible, publication cannot be rolled back.
    // Preserve the IPC objects and populate the result before housekeeping so
    // a rare detach/unlock error cannot turn a committed new segment into an
    // inconsistent "removed on scope exit" outcome.
    payload_segment.Preserve();
    if (options.publish_control)
        control_segment.Preserve();
    writer_lock.Preserve();

    result->payload_shmid = payload_segment.id();
    result->control_shmid = options.publish_control ? control_segment.id() : -1;
    result->semaphore_id = writer_lock.id();
    result->payload_size = layout.total_size;
    result->payload_capacity = payload_segment.capacity();
    result->committed_sequence = committed_sequence;
    result->payload_committed = true;

    std::string control_detach_error;
    std::string payload_detach_error;
    std::string unlock_error;
    const bool control_detached = control_attachment.Detach(&control_detach_error);
    const bool payload_detached = payload_attachment.Detach(&payload_detach_error);
    const bool writer_unlocked = writer_lock.Release(&unlock_error);
    if (!control_detached || !payload_detached || !writer_unlocked)
    {
        std::ostringstream message;
        message << "shared-memory payload was committed, but post-commit cleanup failed";
        if (!control_detached)
            message << "; " << control_detach_error;
        if (!payload_detached)
            message << "; " << payload_detach_error;
        if (!writer_unlocked)
            message << "; " << unlock_error;
        SetError(error, message.str());
        return false;
    }
    result->cleanup_complete = true;
    return true;
}

} // namespace ipc
} // namespace newmap
