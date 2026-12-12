#include "MapBlobTransport.h"

#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <atomic>

#include <sys/ipc.h>
#include <sys/sem.h>
#include <sys/shm.h>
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

class UniqueIpcKeys
{
public:
    UniqueIpcKeys()
    {
        for (int attempt = 0; attempt < 16; ++attempt)
        {
            char path[] = "/tmp/newmap-v2-ipc-XXXXXX";
            const int fd = mkstemp(path);
            if (fd < 0)
                throw std::runtime_error("mkstemp failed");
            close(fd);
            const key_t payload = ftok(path, 'P');
            const key_t control = ftok(path, 'C');
            const key_t semaphore = ftok(path, 'S');
            errno = 0;
            const bool unused =
                payload != static_cast<key_t>(-1) &&
                control != static_cast<key_t>(-1) &&
                semaphore != static_cast<key_t>(-1) &&
                shmget(payload, 1, 0) == -1 && errno == ENOENT;
            errno = 0;
            const bool control_unused =
                unused && shmget(control, 1, 0) == -1 && errno == ENOENT;
            errno = 0;
            const bool semaphore_unused =
                control_unused && semget(semaphore, 1, 0) == -1 && errno == ENOENT;
            if (semaphore_unused)
            {
                path_ = path;
                payload_key = payload;
                control_key = control;
                semaphore_key = semaphore;
                return;
            }
            unlink(path);
        }
        throw std::runtime_error("could not allocate unique System V keys");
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

void remember_ids(newmap::ipc::SharedMemoryPublishResult* result,
                  UniqueIpcKeys* keys)
{
    keys->payload_id = result->payload_shmid;
    keys->control_id = result->control_shmid;
    keys->semaphore_id = result->semaphore_id;
}

std::vector<std::uint8_t> pattern(const std::size_t size, const std::uint8_t seed)
{
    std::vector<std::uint8_t> data(size);
    for (std::size_t index = 0; index < size; ++index)
        data[index] = static_cast<std::uint8_t>(seed + index * 37U);
    return data;
}

bool same_bytes(const std::vector<std::uint8_t>& lhs,
                const std::vector<std::uint8_t>& rhs)
{
    return lhs.size() == rhs.size() && std::memcmp(lhs.data(), rhs.data(), lhs.size()) == 0;
}

} // namespace

int run_test()
{
    UniqueIpcKeys keys;
    newmap::ipc::SharedMemoryPublishOptions publish_options;
    publish_options.payload_key = keys.payload_key;
    publish_options.control_key = keys.control_key;
    publish_options.semaphore_key = keys.semaphore_key;
    publish_options.permissions = 0600;
    publish_options.max_route_entries = 0;
    publish_options.minimum_payload_capacity = 2U * 1024U * 1024U;

    const std::vector<std::uint8_t> first = pattern(1536U * 1024U, 11U);
    newmap::ipc::SharedMemoryPublishResult published;
    std::string error;
    REQUIRE(newmap::ipc::PublishMapBlobSystemV(first, publish_options, &published, &error));
    REQUIRE(published.payload_size == first.size());
    REQUIRE(published.payload_capacity >= publish_options.minimum_payload_capacity);
    remember_ids(&published, &keys);

    newmap::ipc::SharedMemoryReadOptions read_options;
    read_options.control_key = keys.control_key;
    read_options.max_payload_size = 4U * 1024U * 1024U;
    read_options.max_attempts = 100;
    std::vector<std::uint8_t> received;
    REQUIRE(newmap::ipc::ReadMapBlobSystemV(read_options, &received, nullptr, &error));
    REQUIRE(same_bytes(received, first));

    const std::vector<std::uint8_t> second = pattern(512U * 1024U, 200U);
    REQUIRE(newmap::ipc::PublishMapBlobSystemV(second, publish_options, &published, &error));
    REQUIRE(published.payload_size == second.size());
    REQUIRE(newmap::ipc::ReadMapBlobSystemV(read_options, &received, nullptr, &error));
    REQUIRE(same_bytes(received, second));

    const std::vector<std::uint8_t> third = pattern(700U * 1024U, 77U);
    std::atomic<bool> stop{false};
    std::thread writer([&]() {
        for (int index = 0; index < 12; ++index)
        {
            newmap::ipc::SharedMemoryPublishResult current;
            std::string local_error;
            const bool ok = newmap::ipc::PublishMapBlobSystemV(
                index % 2 == 0 ? second : third, publish_options, &current, &local_error);
            REQUIRE(ok);
            REQUIRE(current.payload_committed);
        }
        stop.store(true);
    });
    int reads = 0;
    while (!stop.load() && reads < 40)
    {
        std::vector<std::uint8_t> current;
        std::string local_error;
        REQUIRE(newmap::ipc::ReadMapBlobSystemV(read_options, &current, nullptr, &local_error));
        REQUIRE(same_bytes(current, second) || same_bytes(current, third));
        ++reads;
    }
    writer.join();
    REQUIRE(reads > 0);

    read_options.max_payload_size = 1024U;
    REQUIRE(!newmap::ipc::ReadMapBlobSystemV(read_options, &received, nullptr, &error));
    REQUIRE(received.empty());

    std::vector<std::uint8_t> empty;
    REQUIRE(!newmap::ipc::PublishMapBlobSystemV(empty, publish_options, &published, &error));

    std::cout << "map_blob_transport_test: OK reads=" << reads
              << " payload=" << second.size() << '\n';
    return 0;
}

int main()
{
    try
    {
        return run_test();
    }
    catch (const std::exception& exception)
    {
        std::cerr << "map_blob_transport_test: " << exception.what() << '\n';
        return 1;
    }
}
