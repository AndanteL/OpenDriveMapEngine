include_guard(GLOBAL)

# Locate the exact OSI schema used by NewMapOsi and expose it through a stable
# imported target.  OSI v3.7.0's installed package config contains an upstream
# filename mismatch ("_targets" versus "-targets"), so relying only on
# find_package(open_simulation_interface) makes a valid official installation
# unusable.  Direct discovery also lets installed OpenDrive::NewMapOsi targets
# recreate their transitive dependency without patching the OSI installation.
function(newmap_find_osi_370 target_name)
    if(TARGET "${target_name}")
        return()
    endif()

    # The official config package carries Abseil/utf8_range transitive
    # dependencies required by static Protobuf. FindProtobuf's module target
    # does not consistently propagate them on every supported CMake version.
    find_package(protobuf CONFIG QUIET)
    if(NOT TARGET protobuf::libprotobuf)
        find_package(Protobuf REQUIRED)
    endif()
    set(NEWMAP_OSI_ROOT "" CACHE PATH "Root of an OSI v3.7.0 build or installation")
    find_path(
            NEWMAP_OSI_INCLUDE_DIR
            NAMES osi_groundtruth.pb.h osi_hostvehicledata.pb.h
            HINTS ${NEWMAP_OSI_ROOT}
            PATH_SUFFIXES include/osi3 osi3 .
    )

    if(NEWMAP_OSI_INCLUDE_DIR)
        get_filename_component(_newmap_osi_parent "${NEWMAP_OSI_INCLUDE_DIR}" DIRECTORY)
        get_filename_component(_newmap_osi_prefix "${_newmap_osi_parent}" DIRECTORY)
        if(NOT EXISTS "${_newmap_osi_prefix}/lib" AND NEWMAP_OSI_ROOT)
            set(_newmap_osi_prefix "${NEWMAP_OSI_ROOT}")
        endif()
        find_library(
                NEWMAP_OSI_STATIC_LIBRARY
                NAMES open_simulation_interface_static
                HINTS ${NEWMAP_OSI_ROOT} ${_newmap_osi_prefix}
                PATH_SUFFIXES lib/osi3 osi3 lib .
        )
        find_file(
                NEWMAP_OSI_VERSION_FILE
                NAMES open_simulation_interface-config-version.cmake
                HINTS ${NEWMAP_OSI_ROOT} ${_newmap_osi_prefix}
                PATH_SUFFIXES lib/cmake/open_simulation_interface-3 CMake/open_simulation_interface-3 .
        )
    endif()

    if(NEWMAP_OSI_INCLUDE_DIR AND NEWMAP_OSI_STATIC_LIBRARY AND NEWMAP_OSI_VERSION_FILE)
        file(STRINGS "${NEWMAP_OSI_VERSION_FILE}" _newmap_osi_version_line
             REGEX "set\\(PACKAGE_VERSION [\"']3\\.[0-9]+\\.[0-9]+[\"']\\)")
        if(NOT _newmap_osi_version_line MATCHES "PACKAGE_VERSION [\"']3\\.7\\.0[\"']")
            message(FATAL_ERROR
                    "NewMapOsi requires OSI 3.7.0 exactly; version file is ${NEWMAP_OSI_VERSION_FILE}")
        endif()
        add_library("${target_name}" STATIC IMPORTED)
        set_target_properties(
                "${target_name}" PROPERTIES
                IMPORTED_LOCATION "${NEWMAP_OSI_STATIC_LIBRARY}"
                INTERFACE_INCLUDE_DIRECTORIES "${NEWMAP_OSI_INCLUDE_DIR}"
                INTERFACE_LINK_LIBRARIES protobuf::libprotobuf
        )
        return()
    endif()

    # Corrected distro packages can still provide the conventional target.
    find_package(open_simulation_interface 3.7.0 EXACT CONFIG REQUIRED)
    add_library("${target_name}" INTERFACE IMPORTED)
    set_target_properties(
            "${target_name}" PROPERTIES
            INTERFACE_LINK_LIBRARIES open_simulation_interface::open_simulation_interface_static
    )
endfunction()
