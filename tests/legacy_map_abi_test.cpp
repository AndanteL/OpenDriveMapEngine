#include "LegacyMapData.h"

#include "TestSupport.h"
#include <cstddef>
#include <cstdint>
#include <iostream>

struct PackLeakProbe
{
    char prefix;
    std::uint64_t value;
};

int main()
{
    static_assert(alignof(PackLeakProbe) == alignof(std::uint64_t),
                  "LegacyMapData.h leaked byte packing into its includer");
    static_assert(offsetof(Ponit_3D, roadid) == 0, "Ponit_3D roadid offset changed");
    static_assert(offsetof(Ponit_3D, x) == 4, "Ponit_3D x offset changed");
    static_assert(offsetof(Ponit_3D, t) == 36, "Ponit_3D t offset changed");
    static_assert(offsetof(Lane, predecessor) == 44, "Lane predecessor offset changed");
    static_assert(offsetof(Lane, roadMark) == 124, "Lane roadMark offset changed");
    static_assert(offsetof(RoadInfo, lane) == 44, "RoadInfo lane offset changed");
    static_assert(offsetof(RoadInfo, st_yaw) == 5808, "RoadInfo st_yaw offset changed");
    REQUIRE(kLegacyFixedPayloadBytes == static_cast<std::size_t>(1314379520));
    std::cout << "legacy_map_abi_test: OK\n";
    return 0;
}
