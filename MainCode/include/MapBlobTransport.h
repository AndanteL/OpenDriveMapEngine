#pragma once

#include "SharedMemoryTransport.h"

#include <cstdint>
#include <string>
#include <vector>

namespace newmap
{
namespace ipc
{

// V2 payloads are one immutable byte stream carried inside the existing
// System V control/seqlock envelope. The control segment still reports the
// exact byte length and offsets, so a reader never assumes a fixed section
// layout. The V2 container itself describes its sections.
bool PublishMapBlobSystemV(const std::vector<std::uint8_t>& payload,
                           const SharedMemoryPublishOptions& options,
                           SharedMemoryPublishResult* result,
                           std::string* error = nullptr);

bool ReadMapBlobSystemV(const SharedMemoryReadOptions& options,
                        std::vector<std::uint8_t>* payload,
                        SharedMemoryControlSnapshot* snapshot = nullptr,
                        std::string* error = nullptr);

} // namespace ipc
} // namespace newmap
