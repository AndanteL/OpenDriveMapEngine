#include "../include/FindRoute.h"
#include "../include/MapBlobTransport.h"
#include "../include/MapRequestQueue.h"
#include "../include/V2AppConfig.h"
#include "MapSnapshotV2.h"
#include "OpenDriveMap.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace
{

newmap::app::MapRequestQueue request_queue(16);

class XodrFileSnapshot
{
public:
    XodrFileSnapshot(const std::string& source_path, const std::size_t max_snapshot_bytes)
    {
        Create(source_path, max_snapshot_bytes);
    }
    ~XodrFileSnapshot()
    {
        if (!path_.empty())
            unlink(path_.c_str());
    }
    XodrFileSnapshot(const XodrFileSnapshot&) = delete;
    XodrFileSnapshot& operator=(const XodrFileSnapshot&) = delete;

    bool valid() const { return !path_.empty(); }
    const std::string& path() const { return path_; }
    const std::string& error() const { return error_; }

private:
    static bool SameSourceState(const struct stat& before, const struct stat& after)
    {
        if (before.st_dev != after.st_dev || before.st_ino != after.st_ino ||
            before.st_size != after.st_size || before.st_mtime != after.st_mtime ||
            before.st_ctime != after.st_ctime)
            return false;
#if defined(__APPLE__)
        return before.st_mtimespec.tv_nsec == after.st_mtimespec.tv_nsec &&
               before.st_ctimespec.tv_nsec == after.st_ctimespec.tv_nsec;
#elif defined(__linux__)
        return before.st_mtim.tv_nsec == after.st_mtim.tv_nsec &&
               before.st_ctim.tv_nsec == after.st_ctim.tv_nsec;
#else
        return true;
#endif
    }

    void Create(const std::string& source_path, const std::size_t max_snapshot_bytes)
    {
        int open_flags = O_RDONLY;
#ifdef O_CLOEXEC
        open_flags |= O_CLOEXEC;
#endif
#ifdef O_NOFOLLOW
        open_flags |= O_NOFOLLOW;
#endif
        const int source_fd = open(source_path.c_str(), open_flags);
        if (source_fd < 0)
        {
            error_ = "cannot open source OpenDRIVE: " + std::string(std::strerror(errno));
            return;
        }
        struct stat before{};
        if (fstat(source_fd, &before) != 0 || !S_ISREG(before.st_mode))
        {
            error_ = "source OpenDRIVE is not a readable regular file";
            close(source_fd);
            return;
        }
        if (before.st_size < 0 ||
            static_cast<std::uint64_t>(before.st_size) > max_snapshot_bytes)
        {
            error_ = "source OpenDRIVE exceeds the private snapshot limit";
            close(source_fd);
            return;
        }

        char temporary_path[] = "/tmp/newmap-v2-xodr-XXXXXX";
        const int snapshot_fd = mkstemp(temporary_path);
        if (snapshot_fd < 0)
        {
            error_ = "cannot create private OpenDRIVE snapshot: " +
                     std::string(std::strerror(errno));
            close(source_fd);
            return;
        }
        (void)fchmod(snapshot_fd, 0600);

        bool copied = true;
        std::uint64_t copied_bytes = 0;
        char buffer[64 * 1024];
        for (;;)
        {
            const ssize_t read_count = read(source_fd, buffer, sizeof(buffer));
            if (read_count < 0 && errno == EINTR)
                continue;
            if (read_count < 0)
            {
                error_ = "cannot read source OpenDRIVE: " + std::string(std::strerror(errno));
                copied = false;
                break;
            }
            if (read_count == 0)
                break;
            if (static_cast<std::uint64_t>(read_count) >
                max_snapshot_bytes - copied_bytes)
            {
                error_ = "source OpenDRIVE grew beyond the private snapshot limit";
                copied = false;
                break;
            }
            copied_bytes += static_cast<std::uint64_t>(read_count);
            ssize_t written = 0;
            while (written < read_count)
            {
                const ssize_t write_count =
                    write(snapshot_fd, buffer + written,
                          static_cast<std::size_t>(read_count - written));
                if (write_count < 0 && errno == EINTR)
                    continue;
                if (write_count <= 0)
                {
                    error_ = "cannot write private OpenDRIVE snapshot: " +
                             std::string(std::strerror(errno));
                    copied = false;
                    break;
                }
                written += write_count;
            }
            if (!copied)
                break;
        }

        struct stat after{};
        if (copied && (fstat(source_fd, &after) != 0 || !SameSourceState(before, after)))
        {
            error_ = "source OpenDRIVE changed while it was being snapshotted; retry";
            copied = false;
        }
        if (close(source_fd) != 0 && copied)
        {
            error_ = "cannot close source OpenDRIVE after snapshot";
            copied = false;
        }
        if (close(snapshot_fd) != 0 && copied)
        {
            error_ = "cannot close private OpenDRIVE snapshot";
            copied = false;
        }
        if (!copied)
        {
            unlink(temporary_path);
            return;
        }
        path_ = temporary_path;
    }

    std::string path_;
    std::string error_;
};

void receive_requests(const newmap::v2_app::AppConfig& config)
{
    const int sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd < 0)
    {
        std::cerr << "V2 receiver: socket failed: " << std::strerror(errno) << '\n';
        request_queue.Close();
        return;
    }
    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(config.request_port);
    if (::bind(sock_fd, reinterpret_cast<sockaddr*>(&server_addr), sizeof(server_addr)) < 0)
    {
        std::cerr << "V2 receiver: bind failed: " << std::strerror(errno) << '\n';
        close(sock_fd);
        request_queue.Close();
        return;
    }
    std::cout << "V2 waiting for requests on UDP " << config.request_port
              << " (base_path=" << config.base_path
              << ", st=" << config.st_host << ':' << config.st_port
              << ", max_payload=" << config.max_payload_bytes << "B)\n";
    char buffer[1024];
    while (true)
    {
        sockaddr_in client_addr{};
        socklen_t client_length = sizeof(client_addr);
        const ssize_t received = recvfrom(
            sock_fd, buffer, sizeof(buffer), 0,
            reinterpret_cast<sockaddr*>(&client_addr), &client_length);
        if (received < 0)
        {
            if (errno == EINTR)
                continue;
            std::cerr << "V2 receiver: recvfrom failed: " << std::strerror(errno) << '\n';
            continue;
        }
        if (received != static_cast<ssize_t>(sizeof(newmap::app::MapRequest)))
        {
            std::cerr << "V2 receiver: rejected " << received << "-byte request; expected "
                      << sizeof(newmap::app::MapRequest) << '\n';
            continue;
        }
        newmap::app::MapRequest raw_request{};
        std::memcpy(&raw_request, buffer, sizeof(raw_request));
        if (!std::isfinite(raw_request.start_x) || !std::isfinite(raw_request.start_y) ||
            !std::isfinite(raw_request.end_x) || !std::isfinite(raw_request.end_y))
        {
            std::cerr << "V2 receiver: rejected non-finite coordinates\n";
            continue;
        }
        newmap::app::MapRequest request = raw_request;
        std::string path_error;
        if (!newmap::v2_app::ResolveRequestFilePath(
                config.base_path, raw_request.filename, sizeof(raw_request.filename),
                request.filename, &path_error))
        {
            std::cerr << "V2 receiver: " << path_error << '\n';
            continue;
        }
        if (!request_queue.TryPush(request))
        {
            std::cerr << "V2 receiver: request queue full; dropped " << request.filename << '\n';
            continue;
        }
        std::cout << "V2 request: " << request.filename << " start(" << request.start_x << ","
                  << request.start_y << ") goal(" << request.end_x << "," << request.end_y
                  << ")\n";
    }
}

bool send_st(const newmap::v2_app::AppConfig& config,
             const STCoordinate& start,
             const STCoordinate& goal)
{
    const int sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd < 0)
    {
        std::cerr << "V2 ST: socket failed: " << std::strerror(errno) << '\n';
        return false;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(config.st_port);
    if (inet_pton(AF_INET, config.st_host.c_str(), &address.sin_addr) != 1)
    {
        std::cerr << "V2 ST: invalid destination host: " << config.st_host << '\n';
        close(sock_fd);
        return false;
    }
    struct
    {
        STCoordinate start;
        STCoordinate goal;
    } packet{start, goal};
    const ssize_t sent = sendto(sock_fd, &packet, sizeof(packet), 0,
                                reinterpret_cast<sockaddr*>(&address), sizeof(address));
    close(sock_fd);
    if (sent != static_cast<ssize_t>(sizeof(packet)))
    {
        std::cerr << "V2 ST: send failed: " << std::strerror(errno) << '\n';
        return false;
    }
    return true;
}

bool process_request(const newmap::v2_app::AppConfig& config,
                     const newmap::app::MapRequest& request)
{
    const XodrFileSnapshot snapshot(request.filename, config.max_snapshot_bytes);
    if (!snapshot.valid())
    {
        std::cerr << "V2 request rejected: " << snapshot.error() << '\n';
        return false;
    }
    const odr::OpenDriveMap map(snapshot.path());
    if (!map.is_valid())
    {
        std::cerr << "V2 request rejected: " << map.get_parse_error() << '\n';
        return false;
    }

    STCoordinate start_st;
    STCoordinate goal_st;
    const std::vector<RouteRoad> route = FindRouteDetailed(
        snapshot.path(), request.start_x, request.start_y,
        request.end_x, request.end_y, &start_st, &goal_st);
    if (route.empty())
    {
        std::cerr << "V2 request rejected: no legal route between requested coordinates\n";
        return false;
    }

    newmap::v2::MapSnapshotV2 map_snapshot;
    std::string error;
    if (!map_snapshot.Build(map, newmap::v2::BuildOptions(), &error))
    {
        std::cerr << "V2 snapshot build failed: " << error << '\n';
        return false;
    }
    std::vector<newmap::v2::RouteInput> route_input;
    route_input.reserve(route.size());
    for (const RouteRoad& road : route)
        route_input.push_back(newmap::v2::RouteInput{road.road_id, road.increasing_s});
    if (!map_snapshot.SetRoute(route_input, route.front().road_id, start_st.s, start_st.t,
                               route.back().road_id, goal_st.s, goal_st.t, &error))
    {
        std::cerr << "V2 route snapshot failed: " << error << '\n';
        return false;
    }

    const std::vector<std::uint8_t> payload = map_snapshot.Serialize(&error);
    if (payload.empty())
    {
        std::cerr << "V2 snapshot serialization failed: " << error << '\n';
        return false;
    }
    if (payload.size() > config.max_payload_bytes)
    {
        std::cerr << "V2 request rejected: serialized payload (" << payload.size()
                  << "B) exceeds configured max_payload_bytes ("
                  << config.max_payload_bytes << "B)\n";
        return false;
    }
    newmap::ipc::SharedMemoryPublishOptions options;
    options.payload_key = config.payload_key;
    options.control_key = config.control_key;
    options.semaphore_key = config.semaphore_key;
    options.permissions = 0600;
    options.max_route_entries = 0;
    // Reserve room for the legacy transport's trailing route-count word so any
    // V2 blob up to payload_floor_bytes fits in the persistent segment.
    options.minimum_payload_capacity = config.payload_floor_bytes + sizeof(std::size_t);
    newmap::ipc::SharedMemoryPublishResult publish_result;
    if (!newmap::ipc::PublishMapBlobSystemV(payload, options, &publish_result, &error))
    {
        std::cerr << "V2 shared-memory publication failed: " << error << '\n';
        return false;
    }
    std::cout << "V2 published roads=" << map_snapshot.roads.size()
              << " sections=" << map_snapshot.lane_sections.size()
              << " lanes=" << map_snapshot.lanes.size()
              << " points=" << (map_snapshot.lane_points.size() +
                                map_snapshot.border_points.size() +
                                map_snapshot.road_mark_points.size() +
                                map_snapshot.logic_points.size())
              << " links=" << (map_snapshot.lane_links.size() +
                               map_snapshot.routing_edges.size())
              << " payload=" << payload.size() << "B generation="
              << publish_result.committed_sequence << '\n';
    if (!send_st(config, start_st, goal_st))
        std::cerr << "V2 warning: map published but ST notification failed\n";
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    newmap::v2_app::AppConfig config;
    bool show_help = false;
    std::string config_error;
    if (!newmap::v2_app::ParseAppConfig(
            argc, argv, newmap::v2_app::StdEnvLookup, &config, &show_help, &config_error))
    {
        std::cerr << "V2 configuration error: " << config_error << '\n'
                  << newmap::v2_app::FormatAppUsage(argc > 0 ? argv[0] : "NewMap");
        return EXIT_FAILURE;
    }
    if (show_help)
    {
        std::cout << newmap::v2_app::FormatAppUsage(argc > 0 ? argv[0] : "NewMap");
        return EXIT_SUCCESS;
    }

    std::thread receiver([config] { receive_requests(config); });
    newmap::app::MapRequest request{};
    while (request_queue.WaitPop(&request))
    {
        try
        {
            (void)process_request(config, request);
        }
        catch (const std::exception& exception)
        {
            std::cerr << "V2 request failed: " << exception.what() << '\n';
        }
        catch (...)
        {
            std::cerr << "V2 request failed with an unknown exception\n";
        }
    }
    receiver.join();
    return 0;
}
