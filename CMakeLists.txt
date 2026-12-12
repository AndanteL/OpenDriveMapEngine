cmake_minimum_required(VERSION 3.13)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

project(NewMap VERSION 0.6.0 DESCRIPTION ".xodr library")
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED True)

find_package(Threads REQUIRED)

option(NEWMAP_BUILD_APP "Build the UDP/shared-memory application" ON)
option(NEWMAP_BUILD_OSI "Build the OSI 3.7.0 GroundTruth/HostVehicleData adapter" OFF)
option(NEWMAP_BUILD_TESTS "Build parser, routing and OSI regression tests" ON)

include(GNUInstallDirs)
set(SOURCES
        src/Geometries/Arc.cpp
        src/Geometries/CubicSpline.cpp
        src/Geometries/Line.cpp
        src/Geometries/ParamPoly3.cpp
        src/Geometries/RoadGeometry.cpp
        src/Geometries/Spiral.cpp
        src/Geometries/Spiral/odrSpiral.cpp
        src/Junction.cpp
        src/Lane.cpp
        src/LaneSection.cpp
        src/LaneTopology.cpp
        src/Log.cpp
        src/Mesh.cpp
        src/OpenDriveMap.cpp
        src/RefLine.cpp
        src/Road.cpp
        src/RoadMark.cpp
        src/RoadNetworkMesh.cpp
        src/RoadObject.cpp
        src/RoadSignal.cpp
        src/RoutingGraph.cpp
        src/pugixml.cpp
)

add_library(OpenDrive ${SOURCES})
target_include_directories(
        OpenDrive PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
if(MSVC)
    target_compile_options(OpenDrive PRIVATE /W4)
    set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS 1)
else()
    target_compile_options(OpenDrive PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Keep the modernized route search reusable by both the legacy application and
# focused regression tests.  It remains a static compatibility component
# because the historical API exposes caller-owned ST globals.
add_library(NewMapRouting STATIC MainCode/src/FindRoute.cpp)
target_include_directories(
        NewMapRouting PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(NewMapRouting PUBLIC OpenDrive)
if(MSVC)
    target_compile_options(NewMapRouting PRIVATE /W4)
else()
    target_compile_options(NewMapRouting PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_library(NewMapLegacyTopology STATIC MainCode/src/LegacyLaneTopology.cpp)
target_include_directories(
        NewMapLegacyTopology PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(NewMapLegacyTopology PUBLIC OpenDrive)
if(MSVC)
    target_compile_options(NewMapLegacyTopology PRIVATE /W4)
else()
    target_compile_options(NewMapLegacyTopology PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Keep the legacy shared-memory byte layout and the System V lifecycle in a
# small component that can be tested without linking the multi-gigabyte legacy
# application globals.
if(UNIX)
    add_library(NewMapIpc STATIC MainCode/src/SharedMemoryTransport.cpp)
    target_include_directories(
            NewMapIpc PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    if(MSVC)
        target_compile_options(NewMapIpc PRIVATE /W4)
    else()
        target_compile_options(NewMapIpc PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

if(NEWMAP_BUILD_APP)
    add_executable(NewMap
            MainCode/src/main.cpp
            MainCode/src/tinyxml2.cpp
    )
    target_include_directories(NewMap PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include)
    target_link_libraries(NewMap PRIVATE NewMapRouting NewMapLegacyTopology Threads::Threads)
    if(UNIX)
        target_link_libraries(NewMap PRIVATE NewMapIpc)
    endif()
    if(UNIX AND NOT APPLE)
        target_link_libraries(NewMap PRIVATE rt)
    endif()
    if(MSVC)
        target_compile_options(NewMap PRIVATE /W4)
    else()
        target_compile_options(NewMap PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

if(NEWMAP_BUILD_OSI)
    # The adapter deliberately targets one wire/schema contract.  Do not let a
    # different OSI minor version compile by accident and silently change the
    # generated protobuf API or field semantics.
    include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/NewMapFindOsi370.cmake)
    newmap_find_osi_370(NewMap::Osi370)

    add_library(NewMapOsi src/OsiGroundTruthBuilder.cpp)
    target_include_directories(
            NewMapOsi PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    target_link_libraries(
            NewMapOsi PUBLIC
            OpenDrive
            NewMap::Osi370
    )
    if(MSVC)
        target_compile_options(NewMapOsi PRIVATE /W4)
    else()
        target_compile_options(NewMapOsi PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

if(NEWMAP_BUILD_TESTS)
    enable_testing()

    function(newmap_test_assertions target)
        # Several compatibility tests intentionally use assert().  Release
        # builds must execute those checks instead of compiling them away.
        if(MSVC)
            target_compile_options(${target} PRIVATE /UNDEBUG)
        else()
            target_compile_options(${target} PRIVATE -UNDEBUG)
        endif()
    endfunction()

    add_executable(parser_core_test tests/parser_core_test.cpp)
    target_link_libraries(parser_core_test PRIVATE OpenDrive)
    newmap_test_assertions(parser_core_test)
    add_test(NAME parser_core COMMAND parser_core_test ${CMAKE_CURRENT_SOURCE_DIR})

    add_executable(geometry_unit_test tests/geometry_unit_test.cpp)
    target_link_libraries(geometry_unit_test PRIVATE OpenDrive)
    add_test(NAME geometry_unit COMMAND geometry_unit_test)

    add_executable(routing_graph_test tests/routing_graph_test.cpp)
    target_link_libraries(routing_graph_test PRIVATE OpenDrive)
    newmap_test_assertions(routing_graph_test)
    add_test(NAME routing_graph COMMAND routing_graph_test)

    add_executable(lane_topology_test tests/lane_topology_test.cpp)
    target_link_libraries(lane_topology_test PRIVATE OpenDrive)
    newmap_test_assertions(lane_topology_test)
    add_test(NAME lane_topology COMMAND lane_topology_test ${CMAKE_CURRENT_SOURCE_DIR})

    add_executable(legacy_lane_topology_test tests/legacy_lane_topology_test.cpp)
    target_link_libraries(legacy_lane_topology_test PRIVATE NewMapLegacyTopology)
    newmap_test_assertions(legacy_lane_topology_test)
    add_test(NAME legacy_lane_topology COMMAND legacy_lane_topology_test ${CMAKE_CURRENT_SOURCE_DIR})

    add_executable(routing_lane_direction_test tests/routing_lane_direction_test.cpp)
    target_link_libraries(routing_lane_direction_test PRIVATE OpenDrive)
    newmap_test_assertions(routing_lane_direction_test)
    add_test(NAME routing_lane_direction
             COMMAND routing_lane_direction_test ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/routing_lane_direction.xodr)

    add_executable(routing_find_route_test tests/routing_find_route_test.cpp)
    target_link_libraries(routing_find_route_test PRIVATE NewMapRouting)
    newmap_test_assertions(routing_find_route_test)
    add_test(NAME routing_directional
             COMMAND routing_find_route_test
                     ${CMAKE_CURRENT_SOURCE_DIR}/5555.xodr
                     ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/routing_disconnected_sections.xodr)

    add_executable(routing_xodr_smoke_test tests/routing_xodr_smoke_test.cpp)
    target_link_libraries(routing_xodr_smoke_test PRIVATE NewMapRouting)
    newmap_test_assertions(routing_xodr_smoke_test)
    add_test(NAME routing_real_maps COMMAND routing_xodr_smoke_test ${CMAKE_CURRENT_SOURCE_DIR})

    if(UNIX)
        add_executable(shared_memory_transport_test tests/shared_memory_transport_test.cpp)
        target_link_libraries(shared_memory_transport_test PRIVATE NewMapIpc Threads::Threads)
        newmap_test_assertions(shared_memory_transport_test)
        add_test(NAME shared_memory_transport COMMAND shared_memory_transport_test)

        add_executable(legacy_sampling_bounds_test
                tests/legacy_sampling_bounds_test.cpp
                MainCode/src/tinyxml2.cpp)
        target_link_libraries(
                legacy_sampling_bounds_test PRIVATE
                NewMapRouting
                NewMapLegacyTopology
                NewMapIpc
                Threads::Threads)
        newmap_test_assertions(legacy_sampling_bounds_test)
        add_test(NAME legacy_sampling_bounds
                 COMMAND legacy_sampling_bounds_test bounds ${CMAKE_CURRENT_SOURCE_DIR}/1111.xodr)
        add_test(NAME legacy_lane_metadata
                 COMMAND legacy_sampling_bounds_test metadata
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/legacy_two_sections.xodr)
        add_test(NAME legacy_multi_section_sampling
                 COMMAND legacy_sampling_bounds_test sections
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/legacy_two_sections.xodr)
        add_test(NAME legacy_multi_section_topology
                 COMMAND legacy_sampling_bounds_test topology
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/legacy_topology_sections.xodr)
        add_test(NAME legacy_topology_key_collision
                 COMMAND legacy_sampling_bounds_test collision
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/legacy_topology_collision.xodr)
        add_test(NAME legacy_sampling_slot_collision
                 COMMAND legacy_sampling_bounds_test sampling-collision
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/legacy_sampling_slot_collision.xodr)
        add_test(NAME legacy_signal_default_validity
                 COMMAND legacy_sampling_bounds_test signal
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/osi_signal_default_validity.xodr)
        add_test(NAME legacy_reference_curve
                 COMMAND legacy_sampling_bounds_test reference
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/legacy_reference_curve.xodr)
    endif()

    add_executable(map_request_queue_test tests/map_request_queue_test.cpp)
    target_include_directories(map_request_queue_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include)
    target_link_libraries(map_request_queue_test PRIVATE Threads::Threads)
    newmap_test_assertions(map_request_queue_test)
    add_test(NAME map_request_queue COMMAND map_request_queue_test)

    add_executable(legacy_value_parsing_test tests/legacy_value_parsing_test.cpp)
    target_include_directories(legacy_value_parsing_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include)
    target_link_libraries(legacy_value_parsing_test PRIVATE OpenDrive)
    add_test(NAME legacy_value_parsing COMMAND legacy_value_parsing_test)

    add_executable(legacy_map_abi_test tests/legacy_map_abi_test.cpp)
    target_include_directories(legacy_map_abi_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/MainCode/include)
    newmap_test_assertions(legacy_map_abi_test)
    add_test(NAME legacy_map_abi COMMAND legacy_map_abi_test)

    if(NEWMAP_BUILD_OSI)
        add_executable(osi_ground_truth_builder_test tests/OsiGroundTruthBuilderTest.cpp)
        target_link_libraries(osi_ground_truth_builder_test PRIVATE NewMapOsi)
        newmap_test_assertions(osi_ground_truth_builder_test)
        add_test(NAME osi_ground_truth_shizi COMMAND osi_ground_truth_builder_test ${CMAKE_CURRENT_SOURCE_DIR}/SHIZI.xodr)
        add_test(NAME osi_ground_truth_crossing COMMAND osi_ground_truth_builder_test ${CMAKE_CURRENT_SOURCE_DIR}/Crossing8Course.xodr)
        add_test(NAME osi_ground_truth_signal_default_validity
                 COMMAND osi_ground_truth_builder_test
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/osi_signal_default_validity.xodr)
        add_test(NAME osi_ground_truth_zero_width_connection
                 COMMAND osi_ground_truth_builder_test
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/osi_zero_width_connection.xodr)
        add_test(NAME osi_ground_truth_cross_section_marking
                 COMMAND osi_ground_truth_builder_test
                         ${CMAKE_CURRENT_SOURCE_DIR}/tests/data/osi_cross_section_marking.xodr)
    endif()
endif()

install(
        TARGETS OpenDrive NewMapRouting NewMapLegacyTopology
        EXPORT OpenDriveTargets
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(FILES MainCode/include/FindRoute.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES MainCode/include/MapRequestQueue.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES MainCode/include/LegacyMapData.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES MainCode/include/LegacyLaneTopology.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(UNIX)
    install(
            TARGETS NewMapIpc
            EXPORT OpenDriveTargets
            INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
    install(FILES MainCode/include/SharedMemoryTransport.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()
install(
        DIRECTORY include/
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        PATTERN "OsiGroundTruthBuilder.h" EXCLUDE
)
if(NEWMAP_BUILD_OSI)
    install(
            TARGETS NewMapOsi
            EXPORT OpenDriveTargets
            INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
    install(FILES include/OsiGroundTruthBuilder.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()

include(CMakePackageConfigHelpers)
set(_newmap_package_dir ${CMAKE_INSTALL_LIBDIR}/cmake/OpenDrive)
configure_package_config_file(
        cmake/OpenDriveConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfig.cmake
        INSTALL_DESTINATION ${_newmap_package_dir}
)
write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
)
install(
        EXPORT OpenDriveTargets
        FILE OpenDriveTargets.cmake
        NAMESPACE OpenDrive::
        DESTINATION ${_newmap_package_dir}
)
install(
        FILES
        ${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfigVersion.cmake
        cmake/NewMapFindOsi370.cmake
        DESTINATION ${_newmap_package_dir}
)
