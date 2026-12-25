include(FetchContent)
set(FETCHCONTENT_QUIET OFF)
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

# ---------------------------------------------------------------------------
# Eigen 3.4 (header-only; we bypass Eigen's own CMake and export an INTERFACE target)
# ---------------------------------------------------------------------------
message(STATUS "fetch eigen...")
FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3.4.0
    GIT_SHALLOW TRUE
)
FetchContent_GetProperties(eigen)
if(NOT eigen_POPULATED)
    FetchContent_Populate(eigen)
endif()
add_library(Eigen3_Eigen INTERFACE)
add_library(Eigen3::Eigen ALIAS Eigen3_Eigen)
target_include_directories(Eigen3_Eigen INTERFACE $<BUILD_INTERFACE:${eigen_SOURCE_DIR}>)

# ---------------------------------------------------------------------------
# nlohmann::json
# ---------------------------------------------------------------------------
message(STATUS "fetch json...")
FetchContent_Declare(
    json
    GIT_REPOSITORY https://github.com/nlohmann/json
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE
)
set(JSON_BuildTests OFF)
FetchContent_MakeAvailable(json)

# ---------------------------------------------------------------------------
# fmt, one copy for the whole tree: spdlog (contact_solver's logging) uses it as its external
# fmt, and the air library (Cirrus) uses it directly. Cirrus was written against fmt 8;
# its plain runtime format strings are wrapped in fmt::runtime(); the colored ones are not
# (src/cirrus/IMPORT.md).
# ---------------------------------------------------------------------------
message(STATUS "fetch fmt...")
FetchContent_Declare(
    fmt
    GIT_REPOSITORY https://github.com/fmtlib/fmt.git
    GIT_TAG 10.2.1
    GIT_SHALLOW TRUE
    # nvcc 13 rejects one char32_t literal of format.h (ext/patch_fmt.cmake: the same values as an array; idempotent)
    PATCH_COMMAND ${CMAKE_COMMAND} -DFMT_SRC=<SOURCE_DIR> -P ${CMAKE_CURRENT_SOURCE_DIR}/patch_fmt.cmake
)
set(FMT_INSTALL OFF)
set(FMT_TEST OFF)
set(FMT_DOC OFF)
FetchContent_MakeAvailable(fmt)

# ---------------------------------------------------------------------------
# spdlog on the external fmt above
# ---------------------------------------------------------------------------
message(STATUS "fetch spdlog...")
FetchContent_Declare(
    spdlog
    GIT_REPOSITORY https://github.com/gabime/spdlog.git
    GIT_TAG v1.14.1
    GIT_SHALLOW TRUE
)
set(SPDLOG_BUILD_EXAMPLE OFF)
set(SPDLOG_BUILD_TESTS OFF)
set(SPDLOG_FMT_EXTERNAL ON)
FetchContent_MakeAvailable(spdlog)

# ---------------------------------------------------------------------------
# cuda-api-wrappers (v0.8.2-b1) was fetched here until 2026-10-22: under CUDA 13 its namespace cuda::event collides with
# libcu++'s class cuda::event (CCCL 3.4), so no translation unit with both thrust and the wrappers compiles; the tree's
# only uses (the device span of src/core/typedef.cuh's DBuffer and src/core/buffer2d.cuh) are src/core/device_span.cuh now.
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# zlib + cnpy (.npy keyframe sequences)
# ---------------------------------------------------------------------------
# A system zlib is used when present; otherwise (Windows dev boxes) zlib 1.3.1 is fetched
# and built statically. cnpy reads ZLIB_INCLUDE_DIRS / ZLIB_LIBRARIES.
find_package(ZLIB QUIET)
if(ZLIB_FOUND)
    message(STATUS "zlib: system ${ZLIB_VERSION_STRING}")
    set(ZLIB_INCLUDE_DIRS ${ZLIB_INCLUDE_DIRS})
    set(ZLIB_LIBRARIES ZLIB::ZLIB)
else()
    message(STATUS "zlib: not found, fetching v1.3.1")
    FetchContent_Declare(
        zlib
        GIT_REPOSITORY https://github.com/madler/zlib.git
        GIT_TAG v1.3.1
        GIT_SHALLOW TRUE
    )
    set(ZLIB_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(zlib)
    # we link zlibstatic only: keep the shared zlib (zlib.dll) out of the default build
    set_target_properties(zlib PROPERTIES EXCLUDE_FROM_ALL ON)
    # zconf.h is generated into the binary dir
    set(ZLIB_INCLUDE_DIRS ${zlib_SOURCE_DIR} ${zlib_BINARY_DIR})
    set(ZLIB_LIBRARIES zlibstatic)
endif()
add_subdirectory(cnpy)

# ---------------------------------------------------------------------------
# HouGeoIO (bgeo reader/writer), vendored from coupled_solver
# ---------------------------------------------------------------------------
add_subdirectory(HouGeoIO)

# ---------------------------------------------------------------------------
# Warp's templated McAdams 3x3 SVD (Apache-2.0 + MIT notice), used by src/core/svd3.cuh
# ---------------------------------------------------------------------------
add_library(warp_svd INTERFACE)
target_include_directories(warp_svd INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/warp_svd)

# ---------------------------------------------------------------------------
# Optional viewer
# ---------------------------------------------------------------------------
if(CS_ENABLE_GUI)
    message(STATUS "fetch polyscope...")
    FetchContent_Declare(
        polyscope
        GIT_REPOSITORY https://github.com/nmwsharp/polyscope.git
        GIT_TAG v2.3.0
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(polyscope)
endif()

message(STATUS "contact_solver: external dependencies ready")
