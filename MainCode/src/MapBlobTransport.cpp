#include "MapBlobTransport.h"

#include <map>

namespace newmap
{
namespace ipc
{

bool PublishMapBlobSystemV(const std::vector<std::uint8_t>& payload,
                           const SharedMemoryPublishOptions& options,
                           SharedMemoryPublishResult* result,
                           std::string* error)
{
    if (payload.empty())
    {
        if (error != nullptr)
            *error = "refusing to publish an empty V2 payload";
        if (result != nullptr)
            *result = SharedMemoryPublishResult{};
        return false;
    }
    const std::map<int, int> no_route;
    LegacyPayloadView view;
    view.road_info = ConstBuffer{payload.data(), payload.size()};
    view.route = &no_route;
    view.border_points = ConstBuffer{};
    view.lane_points = ConstBuffer{};
    view.reference_line_points = ConstBuffer{};
    view.road_mark_points = ConstBuffer{};
    view.lane_numbers = ConstBuffer{};
    view.successor_ids = ConstBuffer{};
    view.predecessor_ids = ConstBuffer{};
    view.logical_boundary_points = ConstBuffer{};
    const bool ok = PublishSystemV(view, options, result, error);
    if (ok && result != nullptr)
    {
        // The legacy envelope appends its fixed route-count field after the
        // blob. Report and read only the V2 bytes the caller supplied.
        result->payload_size = payload.size();
    }
    return ok;
}

bool ReadMapBlobSystemV(const SharedMemoryReadOptions& options,
                        std::vector<std::uint8_t>* payload,
                        SharedMemoryControlSnapshot* snapshot,
                        std::string* error)
{
    if (payload == nullptr)
    {
        if (error != nullptr)
            *error = "V2 read destination must not be null";
        return false;
    }
    std::vector<std::uint8_t> raw;
    SharedMemoryControlSnapshot control;
    if (!ReadSystemVBlobPayload(options, &raw, &control, error))
    {
        payload->clear();
        return false;
    }
    const std::uint64_t blob_size =
        control.sizes[static_cast<std::size_t>(LegacySection::RoadInfo)];
    if (blob_size == 0U || blob_size > raw.size())
    {
        payload->clear();
        if (error != nullptr)
            *error = "V2 control section is empty or exceeds the published payload";
        return false;
    }
    raw.resize(static_cast<std::size_t>(blob_size));
    *payload = std::move(raw);
    if (snapshot != nullptr)
    {
        control.payload_size = blob_size;
        *snapshot = control;
    }
    return true;
}

} // namespace ipc
} // namespace newmap
