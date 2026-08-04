# Define the imported targets urdfdom's exported config references but never
# loads. Injected via -DCMAKE_PROJECT_INCLUDE_BEFORE so it runs before any
# target links against them.
#
# Chain: deoxys → libfranka 0.15 → pinocchio → urdfdom. urdfdom's targets file
# names console_bridge::console_bridge and tinyxml2::tinyxml2 without a
# corresponding find_dependency(), so CMake fails with "target was not found"
# unless something else happened to load those configs first. On Ubuntu 24.04
# ROS/robotpkg pulls them in as a side effect; on 22.04 nothing does.
#
# tinyxml2 is the sharper edge: jammy's libtinyxml2-dev ships only a .pc file,
# no CMake config at all, so find_package can never define that target.
#
# Both targets deliberately point at the DISTRO libraries — the same binaries
# urdfdom itself was linked against. Installing a newer tinyxml2 under
# /usr/local would shadow them and risk an ABI mismatch inside urdfdom.

if(NOT TARGET console_bridge::console_bridge)
    find_package(console_bridge QUIET)
endif()

if(NOT TARGET tinyxml2::tinyxml2)
    find_package(tinyxml2 QUIET CONFIG)
endif()

if(NOT TARGET tinyxml2::tinyxml2)
    find_library(_SHIM_TINYXML2_LIB NAMES tinyxml2)
    find_path(_SHIM_TINYXML2_INC NAMES tinyxml2.h)
    if(_SHIM_TINYXML2_LIB AND _SHIM_TINYXML2_INC)
        add_library(tinyxml2::tinyxml2 UNKNOWN IMPORTED)
        set_target_properties(tinyxml2::tinyxml2 PROPERTIES
            IMPORTED_LOCATION "${_SHIM_TINYXML2_LIB}"
            INTERFACE_INCLUDE_DIRECTORIES "${_SHIM_TINYXML2_INC}")
        message(STATUS "shim: tinyxml2::tinyxml2 -> ${_SHIM_TINYXML2_LIB}")
    else()
        message(FATAL_ERROR "shim: tinyxml2 not found; apt install libtinyxml2-dev")
    endif()
endif()

if(NOT TARGET console_bridge::console_bridge)
    message(FATAL_ERROR "shim: console_bridge not found; apt install libconsole-bridge-dev")
endif()
