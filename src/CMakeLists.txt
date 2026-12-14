# ── SLAMForge core library ─────────────────────────────────────────────────────

configure_file(
    "${PROJECT_SOURCE_DIR}/include/slamforge/version.h.in"
    "${PROJECT_BINARY_DIR}/include/slamforge/version.h"
)

add_library(slamforge_core STATIC
    core/camera.cpp
    core/config.cpp
    core/feature_grid.cpp
    core/frame.cpp
    core/keyframe.cpp
    core/map_point.cpp
    core/map.cpp
    core/timing.cpp
    io/map_export.cpp
    io/trajectory_writer.cpp
    features/orb_extractor.cpp
    geometry/se3.cpp
    geometry/triangulation.cpp
    geometry/pnp.cpp
    geometry/sim3.cpp
    tracking/matcher.cpp
    tracking/initializer.cpp
    tracking/tracker.cpp
    mapping/dense_mapper.cpp
    mapping/local_mapper.cpp
    loop_closing/detector.cpp
    loop_closing/verifier.cpp
    loop_closing/corrector.cpp
    loop_closing/loop_closing.cpp
    optimization/ceres_compat.h
    optimization/ba.cpp
    system.cpp
)

# The Python extension links slamforge_core into a shared module.  Building the
# archive as PIC keeps that link valid on ELF and Mach-O platforms.
if(SLAMFORGE_BUILD_PYBIND)
    set_target_properties(slamforge_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

target_include_directories(slamforge_core
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${PROJECT_SOURCE_DIR}/src
)

# Part of the installed target's public build contract: the public headers
# require C++20.
target_compile_features(slamforge_core PUBLIC cxx_std_20)
set_project_warnings(slamforge_core)

# Eigen and OpenCV types appear in the public headers.  Ceres and yaml-cpp are
# implementation details, so consumers do not inherit their include paths or
# compile definitions.
if(TARGET yaml-cpp::yaml-cpp)
    set(SLAMFORGE_YAML_TARGET yaml-cpp::yaml-cpp)
else()
    set(SLAMFORGE_YAML_TARGET yaml-cpp)
endif()
target_link_libraries(slamforge_core
    PUBLIC
        Eigen3::Eigen
        ${OpenCV_LIBS}
    PRIVATE
        Ceres::ceres
        ${SLAMFORGE_YAML_TARGET}
)

if(SLAMFORGE_ENABLE_DENSE AND TARGET ONNXRuntime::ONNXRuntime)
    target_link_libraries(slamforge_core PUBLIC ONNXRuntime::ONNXRuntime)
    target_compile_definitions(slamforge_core PUBLIC SLAMFORGE_HAS_ONNXRUNTIME)
endif()
