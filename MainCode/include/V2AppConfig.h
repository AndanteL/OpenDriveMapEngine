#pragma once
// Runtime configuration parser and request-path resolver for the V2
// UDP/shared-memory application (MainCode/src/main_v2.cpp).
//
// Precedence: defaults < environment variables < command-line arguments.

#include "MapRequestQueue.h"

#include <cctype>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <sstream>
#include <string>

namespace newmap
{
namespace v2_app
{

struct AppConfig
{
    std::string   base_path = "./";
    std::uint16_t request_port = 8080;
    std::uint16_t st_port = 9800;
    std::string   st_host = "127.0.0.1";
    std::size_t   max_payload_bytes = 64U * 1024U * 1024U;
    std::size_t   payload_floor_bytes = 64U * 1024U * 1024U;
    std::size_t   max_snapshot_bytes = 512U * 1024U * 1024U;
    int           payload_key = 0x2678;
    int           control_key = 0x2679;
    int           semaphore_key = 0x267a;
};

using EnvLookup = std::function<const char*(const char*)>;

inline const char* StdEnvLookup(const char* name)
{
    return std::getenv(name);
}

inline std::string NormalizeBasePath(const std::string& raw)
{
    if (raw.empty())
        return "./";
    if (raw.back() == '/')
        return raw;
    return raw + "/";
}

inline bool IsValidIpv4Literal(const std::string& text)
{
    if (text.empty() || text.size() > 15U)
        return false;
    int dots = 0;
    int octet = 0;
    int digits = 0;
    bool leading_zero = false;
    for (std::size_t i = 0; i < text.size(); ++i)
    {
        const char ch = text[i];
        if (ch == '.')
        {
            if (digits == 0 || dots >= 3)
                return false;
            ++dots;
            octet = 0;
            digits = 0;
            leading_zero = false;
        }
        else if (ch >= '0' && ch <= '9')
        {
            if (leading_zero)
                return false;
            if (digits == 0 && ch == '0')
                leading_zero = true;
            octet = octet * 10 + (ch - '0');
            ++digits;
            if (digits > 3 || octet > 255)
                return false;
        }
        else
        {
            return false;
        }
    }
    return dots == 3 && digits > 0;
}

inline bool ParsePort(const std::string& text, std::uint16_t* out)
{
    if (out == nullptr || text.empty())
        return false;
    for (const char ch : text)
        if (ch < '0' || ch > '9')
            return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long val = std::strtoul(text.c_str(), &end, 10);
    if (errno == ERANGE || end == nullptr || *end != '\0' || val == 0UL || val > 65535UL)
        return false;
    *out = static_cast<std::uint16_t>(val);
    return true;
}

// Parses a positive byte count with optional binary unit suffix:
//   plain bytes (e.g. "67108864") or K/KiB, M/MiB, G/GiB (case-insensitive).
inline bool ParseByteSize(const std::string& text, std::size_t* out)
{
    if (out == nullptr || text.empty())
        return false;
    std::size_t digit_end = 0;
    while (digit_end < text.size() && text[digit_end] >= '0' && text[digit_end] <= '9')
        ++digit_end;
    if (digit_end == 0)
        return false;

    const std::string number_part = text.substr(0, digit_end);
    std::string suffix = text.substr(digit_end);
    for (char& ch : suffix)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));

    std::size_t multiplier = 1U;
    if (suffix.empty() || suffix == "b")
        multiplier = 1U;
    else if (suffix == "k" || suffix == "kib")
        multiplier = 1024U;
    else if (suffix == "m" || suffix == "mib")
        multiplier = 1024U * 1024U;
    else if (suffix == "g" || suffix == "gib")
        multiplier = 1024U * 1024U * 1024U;
    else
        return false;

    errno = 0;
    char* end = nullptr;
    const unsigned long long base = std::strtoull(number_part.c_str(), &end, 10);
    if (errno == ERANGE || end == nullptr || *end != '\0' || base == 0ULL)
        return false;
    const unsigned long long max_allowed =
        static_cast<unsigned long long>(std::numeric_limits<std::size_t>::max() - sizeof(std::size_t));
    if (base > max_allowed / multiplier)
        return false;
    *out = static_cast<std::size_t>(base * multiplier);
    return true;
}

// Parses a positive System V IPC key in decimal ("9848") or hex ("0x2678").
// Keys <= 0 (including IPC_PRIVATE == 0) are rejected for named segments.
inline bool ParseIpcKey(const std::string& text, int* out)
{
    if (out == nullptr || text.empty())
        return false;
    int base = 10;
    std::size_t start = 0;
    if (text.size() > 2U && text[0] == '0' && (text[1] == 'x' || text[1] == 'X'))
    {
        base = 16;
        start = 2U;
    }
    for (std::size_t i = start; i < text.size(); ++i)
    {
        const unsigned char ch = static_cast<unsigned char>(text[i]);
        const bool ok = base == 16 ? (std::isxdigit(ch) != 0) : (std::isdigit(ch) != 0);
        if (!ok)
            return false;
    }
    errno = 0;
    char* end = nullptr;
    const long long parsed = std::strtoll(text.c_str(), &end, base);
    if (errno == ERANGE || end == nullptr || *end != '\0' ||
        parsed <= 0LL || parsed > std::numeric_limits<int>::max())
        return false;
    *out = static_cast<int>(parsed);
    return true;
}

inline std::string FormatAppUsage(const char* program_name)
{
    const char* prog = (program_name != nullptr && *program_name != '\0') ? program_name : "NewMap";
    std::ostringstream out;
    out << "Usage: " << prog << " [options]\n"
        << "Options (override corresponding environment variables):\n"
        << "  --base-path <dir>             OpenDRIVE directory (NEWMAP_BASE_PATH, default: ./)\n"
        << "  --request-port <1..65535>     UDP request port (NEWMAP_REQUEST_PORT, default: 8080)\n"
        << "  --st-port <1..65535>          UDP ST reply port (NEWMAP_ST_PORT, default: 9800)\n"
        << "  --st-host <ipv4>              UDP ST reply IPv4 host (NEWMAP_ST_HOST, default: 127.0.0.1)\n"
        << "  --max-payload-bytes <size>    Max V2 payload size, K/M/G allowed (NEWMAP_MAX_PAYLOAD_BYTES, default: 64M)\n"
        << "  --payload-floor-bytes <size>  Shared-memory high-water floor (NEWMAP_PAYLOAD_FLOOR_BYTES, default: max-payload-bytes)\n"
        << "  --max-snapshot-bytes <size>   Max input .xodr size (NEWMAP_MAX_SNAPSHOT_BYTES, default: 512M)\n"
        << "  --payload-key <int|0xhex>     System V payload key (NEWMAP_PAYLOAD_KEY, default: 0x2678)\n"
        << "  --control-key <int|0xhex>     System V control key (NEWMAP_CONTROL_KEY, default: 0x2679)\n"
        << "  --semaphore-key <int|0xhex>   System V semaphore key (NEWMAP_SEMAPHORE_KEY, default: 0x267a)\n"
        << "  -h, --help                    Show this help message and exit\n";
    return out.str();
}

inline bool ParseAppConfig(const int argc,
                           const char* const* argv,
                           const EnvLookup& env_lookup,
                           AppConfig* out,
                           bool* show_help,
                           std::string* error)
{
    if (error != nullptr)
        error->clear();
    if (show_help != nullptr)
        *show_help = false;
    if (out == nullptr)
    {
        if (error != nullptr)
            *error = "V2 configuration output is null";
        return false;
    }

    const auto fail = [&](const std::string& msg) -> bool {
        if (error != nullptr)
            *error = msg;
        return false;
    };

    AppConfig cfg;
    bool max_payload_set = false;
    bool floor_set = false;

    const auto read_env = [&](const char* name, std::string* value) -> bool {
        if (!env_lookup)
            return false;
        const char* raw = env_lookup(name);
        if (raw == nullptr || *raw == '\0')
            return false;
        *value = raw;
        return true;
    };

    std::string val;
    if (read_env("NEWMAP_BASE_PATH", &val))
        cfg.base_path = NormalizeBasePath(val);
    if (read_env("NEWMAP_REQUEST_PORT", &val) && !ParsePort(val, &cfg.request_port))
        return fail("invalid NEWMAP_REQUEST_PORT: " + val);
    if (read_env("NEWMAP_ST_PORT", &val) && !ParsePort(val, &cfg.st_port))
        return fail("invalid NEWMAP_ST_PORT: " + val);
    if (read_env("NEWMAP_ST_HOST", &val))
    {
        if (!IsValidIpv4Literal(val))
            return fail("invalid NEWMAP_ST_HOST IPv4 address: " + val);
        cfg.st_host = val;
    }
    if (read_env("NEWMAP_MAX_PAYLOAD_BYTES", &val))
    {
        if (!ParseByteSize(val, &cfg.max_payload_bytes))
            return fail("invalid NEWMAP_MAX_PAYLOAD_BYTES: " + val);
        max_payload_set = true;
    }
    if (read_env("NEWMAP_PAYLOAD_FLOOR_BYTES", &val))
    {
        if (!ParseByteSize(val, &cfg.payload_floor_bytes))
            return fail("invalid NEWMAP_PAYLOAD_FLOOR_BYTES: " + val);
        floor_set = true;
    }
    if (read_env("NEWMAP_MAX_SNAPSHOT_BYTES", &val) &&
        !ParseByteSize(val, &cfg.max_snapshot_bytes))
        return fail("invalid NEWMAP_MAX_SNAPSHOT_BYTES: " + val);
    if (read_env("NEWMAP_PAYLOAD_KEY", &val) && !ParseIpcKey(val, &cfg.payload_key))
        return fail("invalid NEWMAP_PAYLOAD_KEY: " + val);
    if (read_env("NEWMAP_CONTROL_KEY", &val) && !ParseIpcKey(val, &cfg.control_key))
        return fail("invalid NEWMAP_CONTROL_KEY: " + val);
    if (read_env("NEWMAP_SEMAPHORE_KEY", &val) && !ParseIpcKey(val, &cfg.semaphore_key))
        return fail("invalid NEWMAP_SEMAPHORE_KEY: " + val);

    for (int i = 1; i < argc; ++i)
    {
        if (argv == nullptr || argv[i] == nullptr)
            return fail("null argv entry");
        const std::string arg(argv[i]);
        if (arg == "-h" || arg == "--help")
        {
            if (show_help != nullptr)
                *show_help = true;
            *out = cfg;
            return true;
        }

        std::string opt = arg;
        std::string opt_val;
        const std::size_t eq = arg.find('=');
        const bool has_eq = (eq != std::string::npos);
        if (has_eq)
        {
            opt = arg.substr(0, eq);
            opt_val = arg.substr(eq + 1U);
        }
        const auto take_value = [&](std::string* target) -> bool {
            if (has_eq)
            {
                if (opt_val.empty())
                    return fail("missing value for " + opt);
                *target = opt_val;
                return true;
            }
            if (i + 1 >= argc || argv[i + 1] == nullptr)
                return fail("missing value after " + opt);
            *target = argv[++i];
            if (target->empty())
                return fail("empty value for " + opt);
            return true;
        };

        if (opt == "--base-path")
        {
            if (!take_value(&val))
                return false;
            cfg.base_path = NormalizeBasePath(val);
        }
        else if (opt == "--request-port")
        {
            if (!take_value(&val) || !ParsePort(val, &cfg.request_port))
                return fail("invalid --request-port: " + val);
        }
        else if (opt == "--st-port")
        {
            if (!take_value(&val) || !ParsePort(val, &cfg.st_port))
                return fail("invalid --st-port: " + val);
        }
        else if (opt == "--st-host")
        {
            if (!take_value(&val) || !IsValidIpv4Literal(val))
                return fail("invalid --st-host IPv4 address: " + val);
            cfg.st_host = val;
        }
        else if (opt == "--max-payload-bytes")
        {
            if (!take_value(&val) || !ParseByteSize(val, &cfg.max_payload_bytes))
                return fail("invalid --max-payload-bytes: " + val);
            max_payload_set = true;
        }
        else if (opt == "--payload-floor-bytes")
        {
            if (!take_value(&val) || !ParseByteSize(val, &cfg.payload_floor_bytes))
                return fail("invalid --payload-floor-bytes: " + val);
            floor_set = true;
        }
        else if (opt == "--max-snapshot-bytes")
        {
            if (!take_value(&val) || !ParseByteSize(val, &cfg.max_snapshot_bytes))
                return fail("invalid --max-snapshot-bytes: " + val);
        }
        else if (opt == "--payload-key")
        {
            if (!take_value(&val) || !ParseIpcKey(val, &cfg.payload_key))
                return fail("invalid --payload-key: " + val);
        }
        else if (opt == "--control-key")
        {
            if (!take_value(&val) || !ParseIpcKey(val, &cfg.control_key))
                return fail("invalid --control-key: " + val);
        }
        else if (opt == "--semaphore-key")
        {
            if (!take_value(&val) || !ParseIpcKey(val, &cfg.semaphore_key))
                return fail("invalid --semaphore-key: " + val);
        }
        else
        {
            return fail("unknown option: " + arg);
        }
    }

    if (max_payload_set && !floor_set)
        cfg.payload_floor_bytes = cfg.max_payload_bytes;
    if (cfg.payload_floor_bytes > cfg.max_payload_bytes)
        return fail("payload-floor-bytes cannot exceed max-payload-bytes");
    if (cfg.request_port == cfg.st_port)
        return fail("request-port and st-port must be distinct");
    if (cfg.payload_key == cfg.control_key ||
        cfg.payload_key == cfg.semaphore_key ||
        cfg.control_key == cfg.semaphore_key)
        return fail("System V payload, control and semaphore keys must be distinct");

    cfg.base_path = NormalizeBasePath(cfg.base_path);
    *out = cfg;
    return true;
}

// Validates a raw filename from a UDP MapRequest, joins it with `base_path`,
// and writes the NUL-terminated resolved path back into `resolved_out`.
inline bool ResolveRequestFilePath(const std::string& base_path,
                                   const char* raw_filename,
                                   const std::size_t capacity,
                                   char* resolved_out,
                                   std::string* error)
{
    if (error != nullptr)
        error->clear();
    if (raw_filename == nullptr || resolved_out == nullptr || capacity < 2U)
    {
        if (error != nullptr)
            *error = "invalid request filename buffer";
        return false;
    }
    std::size_t raw_len = 0;
    while (raw_len < capacity && raw_filename[raw_len] != '\0')
        ++raw_len;
    if (raw_len == capacity)
    {
        if (error != nullptr)
            *error = "unterminated request filename";
        return false;
    }
    const std::string filename(raw_filename, raw_len);
    if (!newmap::app::IsSafeXodrFilename(filename))
    {
        if (error != nullptr)
            *error = "rejected unsafe filename: " + filename;
        return false;
    }
    const std::string full_path = NormalizeBasePath(base_path) + filename;
    if (full_path.size() >= capacity)
    {
        if (error != nullptr)
            *error = "resolved path exceeds request filename capacity";
        return false;
    }
    std::memset(resolved_out, 0, capacity);
    std::memcpy(resolved_out, full_path.data(), full_path.size());
    return true;
}

} // namespace v2_app
} // namespace newmap
