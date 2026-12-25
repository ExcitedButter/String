# air: the air solver, built from the Cirrus import (src/cirrus, unmodified upstream @ 4f5331e
# apart from the deltas in src/cirrus/IMPORT.md) plus our additions in this directory.
# C++17 like Cirrus; no translation unit here includes a contact_solver header (design spec §7).
set(AIR_CIRRUS ${CMAKE_SOURCE_DIR}/src/cirrus)

add_library(air STATIC
    ${AIR_CIRRUS}/common/Common.cpp
    ${AIR_CIRRUS}/common/Driver.cpp
    ${AIR_CIRRUS}/common/MetaData.cpp
    ${AIR_CIRRUS}/common/Random.cpp
    ${AIR_CIRRUS}/src/FMParticles.cu
    ${AIR_CIRRUS}/src/FlowMap.cu
    ${AIR_CIRRUS}/src/FluidEuler.cu
    ${AIR_CIRRUS}/src/FluidEulerInitializer.cu
    ${AIR_CIRRUS}/src/FluidParams.cu
    ${AIR_CIRRUS}/src/GMGSolver.cu
    ${AIR_CIRRUS}/src/GPUTimer.cpp
    ${AIR_CIRRUS}/src/HAGrid.cu
    ${AIR_CIRRUS}/src/PoissonGrid.cu
    ${AIR_CIRRUS}/src/PoissonIOFunc.cu
    ${AIR_CIRRUS}/src/PoissonSolver.cu
    ${AIR_CIRRUS}/src/PoissonTile.cu
    ${CMAKE_CURRENT_SOURCE_DIR}/air_euler_handle.cu   # the tests' access to a FluidEuler (air_euler_handle.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/air_solver.cu         # air::AirSolver, the step in two halves (air_solver.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/wall_block.cu         # the side table's block array and ResetWallBlocks (wall_block.cuh)
    ${CMAKE_CURRENT_SOURCE_DIR}/sheets.cu             # the scene's sheets: OBJ meshes and rigid motions (sheets.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/walls.cu              # the triangle lists, the band's lock, the wall build, the hash load (walls.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/components.cu         # the components: labels, table, recentring per component (components.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/robin.cu              # the Robin solve's and the commit's datum, readouts, correction, warm start (robin.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/robin_ldlt.cpp        # the commit's pocket system by Eigen's LDLT, on the host compiler (robin_ldlt.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/boundaries.cu         # the open sides, the solids, the dryer's areas, dye and mass balance (boundaries.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/snapshot.cu           # the snapshot of the particles and the host values before a step, the restore (snapshot.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/air_test_hooks.cu     # the tests' access to the walls, the operator and the particles (air_test_hooks.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/air_graph.cu          # S7: captured graphs per generation, the conditional WHILE node (air_graph.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/air_arena.cu          # S7 P1, A3: thrust's and cub's cached temporaries, the solves' persistent scalars (air_arena.h)
    ${CMAKE_CURRENT_SOURCE_DIR}/nfm_trace.cu          # S7 phase 2 Task 10b: the silent-zero NFM trace (nfm_trace.h)
)
# main.cpp is not part of the library (app/air_run has its own).

target_include_directories(air PUBLIC
    ${AIR_CIRRUS}/src
    ${AIR_CIRRUS}/common
    ${AIR_CIRRUS}/ext        # NanoVDB.h (MPL-2.0)
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(air PUBLIC
    fmt::fmt
    nlohmann_json::nlohmann_json
    Eigen3::Eigen
    CUDA::cudart
)
target_compile_options(air PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--extended-lambda>
    $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>
    $<$<COMPILE_LANGUAGE:CUDA>:-lineinfo>
    # S7 P-R7: the per-thread default stream, a blocking stream (it orders with the legacy stream both ways), so that the CG's
    # kernels can be captured (the legacy stream cannot)
    $<$<COMPILE_LANGUAGE:CUDA>:--default-stream=per-thread>
    $<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:MSVC>>:/bigobj>
    $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CXX_COMPILER_ID:MSVC>>:-Xcompiler=/bigobj>
)
set_target_properties(air PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
    CUDA_RESOLVE_DEVICE_SYMBOLS ON
    CUDA_RUNTIME_LIBRARY Shared
    POSITION_INDEPENDENT_CODE ON
    CXX_STANDARD 17
    CUDA_STANDARD 17
)
# S7 phase 2 Task 10b: the silent-zero NFM samples' trace, a diagnostic build only (OFF: the production code is unchanged, P-RB16)
option(AERO_NFM_TRACE "Trace the NFM pass's samples that no level resolves (diagnostic build)" OFF)
if(AERO_NFM_TRACE)
    target_compile_definitions(air PUBLIC AERO_NFM_TRACE=1)
endif()

# air_facade: the C++17 facade air::Air that S3 includes (S2 P15, section 8; air_facade.h), a second, thin target over air. Its header
# includes no Cirrus header (air_types.h only), and air is linked PRIVATE: a consumer (S3's C++20 code, the test_air_facade* tests)
# links air but inherits only the include directory below, none of air's (Cirrus's src, common and ext, whose generic names
# Common.h, Driver.h, Random.h would meet the consumer's; nlohmann json; Eigen) and none of its options.
add_library(air_facade STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/air_facade.cu   # air::Air: the AirSolver behind the facade's checks (air_facade.h)
)
target_include_directories(air_facade PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(air_facade PRIVATE air)
# UTF-8 sources (CMakeLists.txt at the root): air_facade.cu reaches air_solver.h and the standard and json headers, no GBK file of Cirrus
target_compile_options(air_facade PRIVATE ${CS_MSVC_UTF8})
set_target_properties(air_facade PROPERTIES
    CUDA_RUNTIME_LIBRARY Shared
    POSITION_INDEPENDENT_CODE ON
    CXX_STANDARD 17
    CUDA_STANDARD 17
)
