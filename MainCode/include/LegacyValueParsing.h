#pragma once
// Pure helpers used by the legacy UDP/shared-memory application.  They were
// extracted from MainCode/src/main.cpp so they can be unit tested without
// linking the application's multi-gigabyte global arrays.

#include "Lane.h"
#include "LaneSection.h"
#include "Road.h"
#include "Geometries/CubicSpline.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>

namespace newmap
{
namespace legacy
{

/// Copies `source` into a fixed-size char array, always NUL terminating and
/// zero-filling the tail (truncates when the source does not fit).
template <std::size_t N>
inline void copy_fixed_string(char (&destination)[N], const std::string& source)
{
    static_assert(N > 0, "fixed string destination must not be empty");
    std::memset(destination, 0, N);
    const std::size_t count = std::min(source.size(), N - 1);
    std::memcpy(destination, source.data(), count);
}

/// Strict decimal int parser: optional sign + digits only, no whitespace or
/// trailing garbage, rejects overflow.  `value` is untouched on failure.
inline bool parse_strict_legacy_int(const char* text, int& value)
{
    if (!text || *text == '\0')
        return false;

    const char* cursor = text;
    if (*cursor == '+' || *cursor == '-')
        ++cursor;
    if (*cursor == '\0')
        return false;
    for (const char* digit = cursor; *digit != '\0'; ++digit)
    {
        if (*digit < '0' || *digit > '9')
            return false;
    }

    errno = 0;
    char* end = nullptr;
    const long long parsed = std::strtoll(text, &end, 10);
    if (errno == ERANGE || !end || *end != '\0' ||
        parsed < std::numeric_limits<int>::min() ||
        parsed > std::numeric_limits<int>::max())
    {
        return false;
    }
    value = static_cast<int>(parsed);
    return true;
}

inline bool parse_strict_legacy_int(const std::string& text, int& value)
{
    return parse_strict_legacy_int(text.c_str(), value);
}

inline bool encode_legacy_lane_id(int road_id, int lane_id, int multiplier, int& encoded_id)
{
    const long long encoded = static_cast<long long>(lane_id) +
                              static_cast<long long>(road_id) * multiplier;
    if (encoded < std::numeric_limits<int>::min() ||
        encoded > std::numeric_limits<int>::max())
    {
        return false;
    }
    encoded_id = static_cast<int>(encoded);
    return true;
}

inline bool parse_strict_finite_double(const char* text, double& value)
{
    if (text == nullptr || *text == '\0')
        return false;
    errno = 0;
    char* end = nullptr;
    const double parsed = std::strtod(text, &end);
    if (errno == ERANGE || end == text || !end || *end != '\0' ||
        !std::isfinite(parsed))
        return false;
    value = parsed;
    return true;
}

inline bool parse_speed_kmh(const char* maximum_text,
                     const char* unit_text,
                     double& speed_kmh)
{
    double maximum = 0.0;
    if (!parse_strict_finite_double(maximum_text, maximum) ||
        maximum <= 0.0)
        return false;

    const std::string unit = unit_text ? unit_text : "m/s";
    if (unit.empty() || unit == "m/s")
        speed_kmh = maximum * 3.6;
    else if (unit == "km/h")
        speed_kmh = maximum;
    else if (unit == "mph")
        speed_kmh = maximum * 1.609344;
    else
        return false;
    return std::isfinite(speed_kmh);
}

inline bool parse_road_speed_kmh(const odr::SpeedRecord& speed_record,
                          double& speed_kmh)
{
    return parse_speed_kmh(speed_record.max.c_str(),
                           speed_record.unit.c_str(), speed_kmh);
}

inline odr::CubicSpline get_effective_lane_width(const odr::LaneSection& lane_section,
                                           const odr::Lane& lane)
{
    // OpenDRIVE gives <width> precedence when both width and border occur.
    if (!lane.lane_width.empty())
        return lane.lane_width;
    if (lane.id == 0 || lane.lane_border.empty())
        return {};

    const int inner_lane_id = lane.id > 0 ? lane.id - 1 : lane.id + 1;
    const auto inner_lane = lane_section.id_to_lane.find(inner_lane_id);
    if (inner_lane == lane_section.id_to_lane.end())
        return {};

    // A border record is an absolute outer t-coordinate.  RoadInfo stores a
    // width, so derive it from the adjacent inner border without inventing a
    // value when that inner lane is missing.
    if (lane.id > 0)
        return lane.outer_border.add(inner_lane->second.outer_border.negate());
    return inner_lane->second.outer_border.add(lane.outer_border.negate());
}

} // namespace legacy
} // namespace newmap
