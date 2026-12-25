# Headless runner: cs_run <config.json> [--frames N] [--output DIR]. A scene with an "air" section runs coupled, through the
# coupled runner of aero_couple (S3 §3.6), which brings the air facade; every other scene as before.
add_executable(cs_run cs_run/main.cpp)
target_link_libraries(cs_run PRIVATE contact_solver aero_couple nlohmann_json::nlohmann_json spdlog::spdlog)
target_compile_features(cs_run PRIVATE cxx_std_20)
target_compile_options(cs_run PRIVATE ${CS_MSVC_UTF8})   # UTF-8 sources (CMakeLists.txt at the root)

# CUPTI (the runner's API counter, S7 Task 2). CUDA 12 keeps it under extras/CUPTI/lib64, CUDA 13 under extras/CUPTI/lib/x64,
# which CMake's FindCUDAToolkit (4.3, 2026-10-22) does not probe: the imported target is made here when the module did not find it.
if(NOT TARGET CUDA::cupti)
    find_library(CS_CUPTI_LIB NAMES cupti
                 PATHS "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib/x64" "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib64" NO_DEFAULT_PATH)
    find_path(CS_CUPTI_INCLUDE NAMES cupti.h PATHS "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/include" NO_DEFAULT_PATH)
    if(NOT CS_CUPTI_LIB OR NOT CS_CUPTI_INCLUDE)
        message(FATAL_ERROR "CUPTI not found under ${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI (aero_run's API counter links it)")
    endif()
    add_library(CUDA::cupti UNKNOWN IMPORTED)
    set_target_properties(CUDA::cupti PROPERTIES IMPORTED_LOCATION "${CS_CUPTI_LIB}" INTERFACE_INCLUDE_DIRECTORIES "${CS_CUPTI_INCLUDE}")
    message(STATUS "CUPTI: ${CS_CUPTI_LIB} (made here; FindCUDAToolkit did not find it)")
endif()

# Coupled runner (S3 §3.6, P7): aero_run <scene.json> [--frames N] [--output DIR] [--tets] [--quiet], for a scene with "air";
# C++20, links aero_couple (the driver, the facade's adapter, the runner) and through it the air facade
add_executable(aero_run aero_run/main.cpp aero_run/api_counts.cpp aero_canary/canary.cu)
target_link_libraries(aero_run PRIVATE aero_couple nlohmann_json::nlohmann_json spdlog::spdlog CUDA::cupti)
target_compile_features(aero_run PRIVATE cxx_std_20)
# UTF-8 sources (CMakeLists.txt at the root), as at 83a5db6; --extended-lambda for canary.cu
target_compile_options(aero_run PRIVATE ${CS_MSVC_UTF8} $<$<COMPILE_LANGUAGE:CUDA>:--extended-lambda>)
target_compile_definitions(aero_run PRIVATE EIGEN_NO_CUDA CS_SOURCE_ROOT="${CMAKE_SOURCE_DIR}")
set_target_properties(aero_run PROPERTIES CUDA_SEPARABLE_COMPILATION ON CUDA_RUNTIME_LIBRARY Shared)
# CUPTI's DLL beside the executable (it is not on PATH: extras/CUPTI/lib64 of the toolkit)
file(GLOB CS_CUPTI_DLLS "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib64/cupti64_*.dll" "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib/x64/cupti64_*.dll")   # CUDA 12; CUDA 13
if(CS_CUPTI_DLLS)
    add_custom_command(TARGET aero_run POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CS_CUPTI_DLLS} $<TARGET_FILE_DIR:aero_run>)
endif()

# S7's canary (doc/aero-s7-performance-spec.md section 4.1 item 2; aero_run --canary runs the same code from Task 2 of the phase-1 plan)
add_executable(aero_canary aero_canary/main.cpp aero_canary/canary.cu)
target_link_libraries(aero_canary PRIVATE aero_couple nlohmann_json::nlohmann_json)
target_compile_features(aero_canary PRIVATE cxx_std_20)
target_compile_definitions(aero_canary PRIVATE EIGEN_NO_CUDA CS_SOURCE_ROOT="${CMAKE_SOURCE_DIR}")
target_compile_options(aero_canary PRIVATE ${CS_MSVC_UTF8} $<$<COMPILE_LANGUAGE:CUDA>:--extended-lambda>)
set_target_properties(aero_canary PROPERTIES CUDA_SEPARABLE_COMPILATION ON CUDA_RUNTIME_LIBRARY Shared)

# Offline viewer of a run (S3 §3.7, P14), built only with CS_ENABLE_GUI (preset win-release-gui-double): aero_view <run_dir>
# [--record DIR] [--camera ...] [--frames a:b[:step]] [--field ...] [--slice ...] [--extra-mesh ...] [--cylinder ...] [--box ...]
# [--plane ...] [--size WxH] (app/aero_view/README.md). Host code only: cs_host (the scene description and builder, the mesh
# loaders with bgeo through HouGeoIO, cnpy) and polyscope; the air's dumps through src/air/air_dump_reader.h, which includes no
# Cirrus header (the air library is not linked). The GUI block used to name duo's cs_view, whose source was never in this tree.
if(CS_ENABLE_GUI)
    add_executable(aero_view aero_view/main.cpp aero_view/options.cpp aero_view/render.cpp aero_view/run_data.cpp aero_view/air_field.cpp)
    target_link_libraries(aero_view PRIVATE cs_host nlohmann_json::nlohmann_json spdlog::spdlog polyscope stb glfw glm::glm)
    # stb, glfw and glm are polyscope's, and the viewer includes them itself (stb_image_write.h and glm in render.cpp, GLFW/glfw3.h in
    # main.cpp's recording window); polyscope links glfw PRIVATE, so they are named here and not left to what polyscope re-exports
    target_compile_features(aero_view PRIVATE cxx_std_20)
    target_compile_options(aero_view PRIVATE ${CS_MSVC_UTF8})
endif()

# Air solver runner (C++17, links the air library only)
add_executable(air_run air_run/main.cpp)
target_link_libraries(air_run PRIVATE air)
set_target_properties(air_run PROPERTIES CXX_STANDARD 17 CUDA_STANDARD 17 CUDA_RUNTIME_LIBRARY Shared)
# its main.cpp and the Cirrus headers it reaches are ASCII or UTF-8 (no GBK file among them)
target_compile_options(air_run PRIVATE ${CS_MSVC_UTF8})
