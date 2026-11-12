# Cyberwave shared geometry core.
#
# Dependency-free C++20: no Eigen, no fmt, no gtest. Everything that consumes
# this -- the Python extension, the WASM bundle, the C++ SDK, an Android native
# build -- must be able to compile it with nothing but a standard library, so
# adding a dependency here is a cross-cutting decision, not a local one.
#
# C++20 is the repo's newer C++ baseline: the edge-runtime driver common lib,
# the ROS 2 C++ driver template and the native camera drivers all build at 20.
# The core uses no C++20 feature -- it is written to the same subset it always
# was -- so the standard here is about not being the one target that holds a
# consumer back, not about what the sources need.
cmake_minimum_required(VERSION 3.14)

# 0.2.7: quat::to_rpy and quat::to_yaw read roll and yaw from the quaternion's
#        half-angle pairs instead of the rotation matrix. Read off the matrix,
#        each angle carried its own ~1e-16 / cos(pitch) error, so from_rpy of
#        the result missed the input by up to 3.5e-4 just outside the old
#        cos(pitch) < 1e-12 pole test (3.6e-6 at 1e-10 rad from vertical). The
#        round trip is now exact to rounding (~5e-16) everywhere off the pole,
#        and the pole tolerance moved to 1e-14 on the vanishing pair's length
#        (about 1.4e-14 rad), so the roll dropped there costs at most that much.
#        The pole branch also folds its yaw into (-pi, pi] like every other
#        branch; golden quat.to_rpy/to_yaw.negative_w moved from 3pi/2 to -pi/2,
#        the same rotation. The split reads q and -q through one sign (first
#        nonzero of w, x, y, z positive, every -0.0 made +0.0), so both report
#        the same bits, as the matrix route did. The torch kernel moved with
#        it. Other values move in the last ulp only.
# 0.2.6: exposed fk::resolve_chain over the C ABI (cw_geom_resolve_chain and
#        the cw_geom_chain_* accessors) and the Python binding
#        (RobotTree.resolve_chain) -- compute_frame_pose has always walked this
#        chain internally; what was missing was a way to ask which joints a
#        frame *would* need before any joint state exists. One traversal change
#        rode along: a chain through a link two joints claim is now refused with
#        ambiguous_parent instead of composed through whichever joint is listed
#        first (CONVENTIONS.md section 5). The backend's own walk
#        (twin_link_kinematics.py) still keeps the last joint; moving it onto
#        resolve_chain is a follow-up. The golden case fk.pose.broken_tree.b
#        moved from no_root to ambiguous_parent; that frame was unresolvable
#        either way. No numeric change.
# 0.2.5: added quat::nearest_from_matrix (cw_geom_quat_nearest_from_matrix):
#        the proper rotation nearest an arbitrary 3x3, the deliberately lenient
#        counterpart of from_matrix for frames built from measured axes. Every
#        existing call keeps its numerics.
# 0.2.4: skipped -- open PR #4018 uses 0.2.4.
# 0.2.3: the wheel is tagged py3-none-<platform> instead of once per CPython.
#        Nothing in the package binds to the CPython ABI -- the core is loaded
#        with ctypes -- so the interpreter tag only ever made the package
#        uninstallable on a Python newer than the last release. No change to
#        the C++ surface, the numerics or the Python API.
# 0.2.2: cyberwave_geometry.torch gained quat_inv, quat_from_euler_xyz and
#        quat_from_axis_angle, checked against the existing golden cases, so
#        the RL tasks need nothing from mjlab's math module but sampling. The
#        C++ surface and its numerics are unchanged.
# 0.2.1: skipped -- open PR #3529 uses 0.2.1 for separate fk / C-ABI work.
# 0.2.0: renamed the three accessors that did not read as conversions --
#        quat::yaw -> to_yaw, geo::compass_heading_deg -> to_compass_heading_deg,
#        geo::ned_rpy -> to_ned_rpy, and the matching cw_geom_* entry points.
#        Fixed quat::to_yaw at gimbal lock, where it disagreed with to_rpy.
#        Added the Pose conversions and the missing WASM exports.
# 0.1.2: added the geodetic module (geo::, cw_geom_geo_*), which grows the
#        surface without changing any existing numeric behaviour.
# 0.1.1: added quat::slerp / quat::nlerp.
# 0.1.0: first release.
#
# The version is what a conformance-tested binding pins against. Bump the minor
# whenever numeric behaviour changes and the patch when the surface grows, so a
# stale artifact -- a wheel or a Docker layer built before the change -- fails
# on its version pin rather than at the call site with an AttributeError.
project(CyberwaveGeometry VERSION 0.2.7 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(CYBERWAVE_GEOMETRY_BUILD_TESTS "Build cyberwave geometry tests" ON)
option(CYBERWAVE_GEOMETRY_BUILD_C_API "Build the stable C ABI shared library" ON)

set(CYBERWAVE_GEOMETRY_SOURCES
    src/errors.cpp
    src/geodetic.cpp
    src/quaternion.cpp
    src/transform.cpp
    src/fk.cpp
    src/version.cpp
)

add_library(cyberwave_geometry ${CYBERWAVE_GEOMETRY_SOURCES})
add_library(Cyberwave::Geometry ALIAS cyberwave_geometry)

target_include_directories(cyberwave_geometry
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# PUBLIC is a floor, not a cap: a consumer may build at a later standard, but
# not at an earlier one. Anything that links Cyberwave::Geometry therefore has
# to be at C++20 too -- which today is nothing in-tree (the core is reached
# through the C ABI and the WASM bundle), and is why this can move now rather
# than after a migration. cyberwave-sdks/cyberwave-cpp is still at 17 and has to
# move before it can link this target.
target_compile_features(cyberwave_geometry PUBLIC cxx_std_20)
set_target_properties(cyberwave_geometry PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
    # An ALIAS is build-tree only; EXPORT_NAME is what makes an installed
    # consumer's find_package see Cyberwave::Geometry rather than
    # Cyberwave::cyberwave_geometry. Without it the two spellings diverge and
    # only the in-tree build works.
    EXPORT_NAME Geometry
)

if(MSVC)
    target_compile_options(cyberwave_geometry PRIVATE /W4 /WX)
else()
    target_compile_options(cyberwave_geometry PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(CYBERWAVE_GEOMETRY_BUILD_C_API)
    add_library(cyberwave_geometry_c SHARED src/c_api.cpp)
    add_library(Cyberwave::GeometryC ALIAS cyberwave_geometry_c)
    target_link_libraries(cyberwave_geometry_c PRIVATE cyberwave_geometry)
    target_include_directories(cyberwave_geometry_c
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    set_target_properties(cyberwave_geometry_c PROPERTIES
        VERSION ${PROJECT_VERSION}
        SOVERSION ${PROJECT_VERSION_MAJOR}
        EXPORT_NAME GeometryC
        # Only the cw_geom_* entry points are exported; everything else stays
        # internal so the ABI surface is exactly what c_api.h declares.
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
    )
    if(NOT MSVC)
        target_compile_options(cyberwave_geometry_c PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    # CXX_VISIBILITY_PRESET only governs this target's own objects. The core is
    # linked in as a static archive, and an archive's symbols keep the
    # visibility they were compiled with, so without this the whole C++ API
    # leaks out of a library whose entire point is that its surface is exactly
    # what c_api.h declares. --exclude-libs is GNU ld / lld only; on other
    # linkers the extra symbols are cosmetic rather than harmful.
    if(UNIX AND NOT APPLE)
        target_link_options(cyberwave_geometry_c PRIVATE "LINKER:--exclude-libs,ALL")
    endif()
endif()

if(CYBERWAVE_GEOMETRY_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

install(TARGETS cyberwave_geometry
    EXPORT CyberwaveGeometryTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
if(CYBERWAVE_GEOMETRY_BUILD_C_API)
    install(TARGETS cyberwave_geometry_c
        EXPORT CyberwaveGeometryTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
endif()
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/CyberwaveGeometryConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    # SameMajorVersion: while the core is 0.x a minor bump signals a numeric
    # behaviour change, which a conformance-tested binding wants to notice, but
    # not one that should lock a 0.x consumer out at configure time.
    COMPATIBILITY SameMajorVersion
)
configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/CyberwaveGeometryConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/CyberwaveGeometryConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyberwaveGeometry
)
install(EXPORT CyberwaveGeometryTargets
    FILE CyberwaveGeometryTargets.cmake
    NAMESPACE Cyberwave::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyberwaveGeometry
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/CyberwaveGeometryConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/CyberwaveGeometryConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyberwaveGeometry
)
