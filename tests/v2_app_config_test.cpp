// Unit tests for V2 runtime configuration (environment variables + CLI flags)
// and UDP request filename resolution (MainCode/include/V2AppConfig.h).

#include "V2AppConfig.h"
#include "TestSupport.h"

#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace
{
using namespace newmap::v2_app;

EnvLookup MakeEnv(const std::map<std::string, std::string>& table)
{
    return [&table](const char* key) -> const char* {
        if (key == nullptr)
            return nullptr;
        const auto found = table.find(key);
        return found == table.end() ? nullptr : found->second.c_str();
    };
}

bool ParseArgs(const std::vector<const char*>& args,
               const std::map<std::string, std::string>& env,
               AppConfig* out,
               bool* help = nullptr,
               std::string* error = nullptr)
{
    return ParseAppConfig(static_cast<int>(args.size()), args.data(),
                          MakeEnv(env), out, help, error);
}

void TestDefaults()
{
    AppConfig cfg;
    bool help = true;
    std::string error = "stale";
    CHECK(ParseArgs({"NewMap"}, {}, &cfg, &help, &error));
    CHECK(!help);
    CHECK(error.empty());
    CHECK(cfg.base_path == "./");
    CHECK(cfg.request_port == 8080);
    CHECK(cfg.st_port == 9800);
    CHECK(cfg.st_host == "127.0.0.1");
    CHECK(cfg.max_payload_bytes == 64U * 1024U * 1024U);
    CHECK(cfg.payload_floor_bytes == 64U * 1024U * 1024U);
    CHECK(cfg.max_snapshot_bytes == 512U * 1024U * 1024U);
    CHECK(cfg.payload_key == 0x2678);
    CHECK(cfg.control_key == 0x2679);
    CHECK(cfg.semaphore_key == 0x267a);
}

void TestEnvironmentVariables()
{
    AppConfig cfg;
    std::string error;
    const std::map<std::string, std::string> env = {
        {"NEWMAP_BASE_PATH", "/opt/vtd/maps"},
        {"NEWMAP_REQUEST_PORT", "18080"},
        {"NEWMAP_ST_PORT", "19800"},
        {"NEWMAP_ST_HOST", "10.0.2.15"},
        {"NEWMAP_MAX_PAYLOAD_BYTES", "128MiB"},
        {"NEWMAP_MAX_SNAPSHOT_BYTES", "1G"},
        {"NEWMAP_PAYLOAD_KEY", "0x3100"},
        {"NEWMAP_CONTROL_KEY", "0x3101"},
        {"NEWMAP_SEMAPHORE_KEY", "12546"}};
    CHECK(ParseArgs({"NewMap"}, env, &cfg, nullptr, &error));
    CHECK(cfg.base_path == "/opt/vtd/maps/"); // trailing slash normalized
    CHECK(cfg.request_port == 18080);
    CHECK(cfg.st_port == 19800);
    CHECK(cfg.st_host == "10.0.2.15");
    CHECK(cfg.max_payload_bytes == 128U * 1024U * 1024U);
    // Floor tracks max_payload_bytes when floor wasn't set separately.
    CHECK(cfg.payload_floor_bytes == 128U * 1024U * 1024U);
    CHECK(cfg.max_snapshot_bytes == 1024U * 1024U * 1024U);
    CHECK(cfg.payload_key == 0x3100);
    CHECK(cfg.control_key == 0x3101);
    CHECK(cfg.semaphore_key == 12546);
}

void TestCliOverridesEnvironment()
{
    AppConfig cfg;
    std::string error;
    const std::map<std::string, std::string> env = {
        {"NEWMAP_BASE_PATH", "/from/env"},
        {"NEWMAP_REQUEST_PORT", "8081"},
        {"NEWMAP_ST_PORT", "9801"},
        {"NEWMAP_ST_HOST", "127.0.0.2"},
        {"NEWMAP_MAX_PAYLOAD_BYTES", "32M"}};
    const std::vector<const char*> args = {
        "NewMap",
        "--base-path=/from/cli",
        "--request-port", "9090",
        "--st-port=9091",
        "--st-host", "192.168.1.10",
        "--max-payload-bytes", "96M",
        "--payload-floor-bytes=48M",
        "--max-snapshot-bytes", "256MiB",
        "--payload-key", "0x4000",
        "--control-key=0x4001",
        "--semaphore-key", "0x4002"};
    CHECK(ParseArgs(args, env, &cfg, nullptr, &error));
    CHECK(cfg.base_path == "/from/cli/");
    CHECK(cfg.request_port == 9090);
    CHECK(cfg.st_port == 9091);
    CHECK(cfg.st_host == "192.168.1.10");
    CHECK(cfg.max_payload_bytes == 96U * 1024U * 1024U);
    CHECK(cfg.payload_floor_bytes == 48U * 1024U * 1024U);
    CHECK(cfg.max_snapshot_bytes == 256U * 1024U * 1024U);
    CHECK(cfg.payload_key == 0x4000);
    CHECK(cfg.control_key == 0x4001);
    CHECK(cfg.semaphore_key == 0x4002);
}

void TestHelpAndInvalidInputs()
{
    AppConfig cfg;
    bool help = false;
    std::string error;
    CHECK(ParseArgs({"NewMap", "--help"}, {}, &cfg, &help, &error));
    CHECK(help);
    help = false;
    CHECK(ParseArgs({"NewMap", "-h"}, {}, &cfg, &help, &error));
    CHECK(help);
    CHECK(FormatAppUsage("NewMap").find("--request-port") != std::string::npos);

    CHECK(!ParseAppConfig(1, nullptr, MakeEnv({}), nullptr, &help, &error));

    const std::vector<std::vector<const char*>> bad_cli = {
        {"NewMap", "--unknown"},
        {"NewMap", "--request-port"},
        {"NewMap", "--request-port="},
        {"NewMap", "--request-port", "0"},
        {"NewMap", "--request-port", "65536"},
        {"NewMap", "--request-port", "-1"},
        {"NewMap", "--request-port", "80a"},
        {"NewMap", "--request-port", "8080", "--st-port", "8080"}, // port collision
        {"NewMap", "--st-host", "256.0.0.1"},
        {"NewMap", "--st-host", "127.0.1"},
        {"NewMap", "--st-host", "127.0.0.01"}, // leading zero ambiguity
        {"NewMap", "--st-host", "localhost"},
        {"NewMap", "--max-payload-bytes", "0"},
        {"NewMap", "--max-payload-bytes", "-10"},
        {"NewMap", "--max-payload-bytes", "64TB"},
        {"NewMap", "--max-payload-bytes", "999999999999999999G"},
        {"NewMap", "--max-payload-bytes", "32M", "--payload-floor-bytes", "64M"},
        {"NewMap", "--payload-key", "0"},
        {"NewMap", "--payload-key", "-5"},
        {"NewMap", "--payload-key", "0x"},
        {"NewMap", "--payload-key", "0x2679"}, // collides with default control_key
    };
    for (const auto& args : bad_cli)
    {
        error.clear();
        CHECK(!ParseArgs(args, {}, &cfg, &help, &error));
        CHECK(!error.empty());
    }

    CHECK(!ParseArgs({"NewMap"}, {{"NEWMAP_REQUEST_PORT", "99999"}}, &cfg, nullptr, &error));
    CHECK(!ParseArgs({"NewMap"}, {{"NEWMAP_ST_HOST", "999.1.1.1"}}, &cfg, nullptr, &error));
    CHECK(!ParseArgs({"NewMap"}, {{"NEWMAP_MAX_PAYLOAD_BYTES", "0"}}, &cfg, nullptr, &error));
    CHECK(!ParseArgs({"NewMap"}, {{"NEWMAP_CONTROL_KEY", "0x2678"}}, &cfg, nullptr, &error));
}

void TestResolveRequestFilePath()
{
    char raw[32]{};
    char out[32]{};
    std::string error;

    // Missing trailing slash in base_path is normalized AND written into `out`.
    std::strncpy(raw, "1111.xodr", sizeof(raw) - 1U);
    CHECK(ResolveRequestFilePath("/data/maps", raw, sizeof(raw), out, &error));
    CHECK(std::string(out) == "/data/maps/1111.xodr");

    // Empty base_path defaults to "./".
    CHECK(ResolveRequestFilePath("", raw, sizeof(raw), out, &error));
    CHECK(std::string(out) == "./1111.xodr");

    // Unsafe filenames are rejected (path traversal, subdirectories, wrong ext).
    for (const char* unsafe : {"../1111.xodr", "sub/1111.xodr", "sub\\1111.xodr", "1111.xml", ""})
    {
        std::memset(raw, 0, sizeof(raw));
        std::strncpy(raw, unsafe, sizeof(raw) - 1U);
        CHECK(!ResolveRequestFilePath("./", raw, sizeof(raw), out, &error));
        CHECK(!error.empty());
    }

    // Unterminated raw buffer is rejected instead of truncated.
    std::memset(raw, 'a', sizeof(raw));
    CHECK(!ResolveRequestFilePath("./", raw, sizeof(raw), out, &error));

    // Resolved path exceeding capacity is rejected.
    std::memset(raw, 0, sizeof(raw));
    std::strncpy(raw, "1111.xodr", sizeof(raw) - 1U);
    CHECK(!ResolveRequestFilePath("/very/long/directory/prefix/here", raw, sizeof(raw), out, &error));
}

} // namespace

int main()
{
    TestDefaults();
    TestEnvironmentVariables();
    TestCliOverridesEnvironment();
    TestHelpAndInvalidInputs();
    TestResolveRequestFilePath();
    return newmap_test::finish("v2_app_config_test");
}
