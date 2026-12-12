#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstring>
#include <mutex>
#include <queue>
#include <string>
#include <type_traits>

namespace newmap
{
namespace app
{

#pragma pack(push, 1)
struct MapRequest
{
    char filename[100]{};
    double start_x = 0.0;
    double start_y = 0.0;
    double end_x = 0.0;
    double end_y = 0.0;
};
#pragma pack(pop)

static_assert(sizeof(MapRequest) == 132, "UDP request ABI changed");
static_assert(alignof(MapRequest) == 1, "UDP request ABI must remain byte-packed");
static_assert(std::is_trivially_copyable<MapRequest>::value, "UDP request must be trivially copyable");

inline bool IsSafeXodrFilename(const std::string& filename)
{
    if (filename.empty() || filename == "." || filename == ".." ||
        filename.find('/') != std::string::npos || filename.find('\\') != std::string::npos ||
        filename.find("..") != std::string::npos)
        return false;
    const std::string suffix = ".xodr";
    return filename.size() >= suffix.size() &&
           filename.compare(filename.size() - suffix.size(), suffix.size(), suffix) == 0;
}

class MapRequestQueue
{
public:
    explicit MapRequestQueue(const std::size_t capacity) : capacity_(capacity) {}

    bool TryPush(const MapRequest& request)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_ || capacity_ == 0 || queue_.size() >= capacity_)
                return false;
            queue_.push(request);
        }
        ready_.notify_one();
        return true;
    }

    bool WaitPop(MapRequest* request)
    {
        if (request == nullptr)
            return false;
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return closed_ || !queue_.empty(); });
        if (queue_.empty())
            return false;
        *request = queue_.front();
        queue_.pop();
        return true;
    }

    void Close()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        ready_.notify_all();
    }

    std::size_t size() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

private:
    const std::size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    std::queue<MapRequest> queue_;
    bool closed_ = false;
};

} // namespace app
} // namespace newmap
