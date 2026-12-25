# Every test/test_*.cu or test/test_*.cpp becomes one CTest executable linking the whole
# solver. Adding a test = adding a file (no CMake edit). Tests are assert-based and return
# non-zero on failure; they may read assets from CS_TEST_ASSET_DIR and configs from
# CS_TEST_CONFIG_DIR. The exception is test_air_*: those build at C++17 against the air
# library alone (see the loop below), but for test_air_*_cxx20, a C++20 check of a Cirrus-free header,
# and test_air_facade*, which link the facade air_facade instead; and test_couple_* and test_aero_*, which link the
# coupled step's library aero_couple (and through it the air facade).
include(add_cuda_test)

file(GLOB CS_TEST_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/test_*.cu
    ${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp
)

foreach(_src ${CS_TEST_SOURCES})
    get_filename_component(_name ${_src} NAME_WE)
    if(_name MATCHES "^test_air_facade")
        # The facade's tests (S2 P15): they link air_facade instead of air, so that air_facade.h is all of air they can include
        # (air is linked PRIVATE: none of its include directories reach them). test_air_facade_cxx20 is the C++20 check of the
        # header, the others are C++17.
        if(_name MATCHES "_cxx20$")
            set(_std 20)
        else()
            set(_std 17)
        endif()
        add_cu_test(${_name}
            SOURCES ${_src}
            LINKS air_facade
            CXX_STANDARD ${_std}
            CUDA_STANDARD ${_std}
            NO_EIGEN
        )
    elseif(_name MATCHES "^test_air_.*_cxx20$")
        # A C++20 translation unit that includes a header of src/air made to include no Cirrus header (air_dump_reader.h, S2 P14):
        # the check that S3's C++20 code may include it. It links nothing of air.
        add_cu_test(${_name}
            SOURCES ${_src}
            CXX_STANDARD 20
            CUDA_STANDARD 20
            NO_EIGEN
        )
    elseif(_name MATCHES "^test_air_")
        # Air tests: C++17 like Cirrus; they link the air library only (design spec §7: no
        # translation unit includes both the C++20 contact solver and the C++17 air code).
        add_cu_test(${_name}
            SOURCES ${_src}
            LINKS air
            CXX_STANDARD 17
            CUDA_STANDARD 17
            NO_EIGEN
        )
    elseif(_name MATCHES "^test_couple_|^test_aero_")
        # The coupled step's tests (S3 §7): C++20 like the contact solver; they link aero_couple, which brings cs_device, cs_host
        # and S2's air_facade (PRIVATE: no include directory of src/air reaches them). Most run the driver against MockAir;
        # test_couple_facade_smoke runs it on the real air through FacadeAir, and includes air/air_facade.h (through src/) for
        # its pass-through check; test_couple_redo's last case runs the redo on the real air through FacadeAir too.
        # test_aero_run_options (S7 D8: aero_run's --profile and --set, the acceleration section's profiles) links it the same way.
        add_cu_test(${_name}
            SOURCES ${_src}
            LINKS aero_couple nlohmann_json::nlohmann_json spdlog::spdlog
            CXX_STANDARD 20
            CUDA_STANDARD 20
        )
        target_compile_definitions(${_name} PRIVATE EIGEN_NO_CUDA)
        target_include_directories(${_name} PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/src/core ${CMAKE_SOURCE_DIR}/src/ccd)
    else()
        add_cu_test(${_name}
            SOURCES ${_src}
            LINKS contact_solver nlohmann_json::nlohmann_json spdlog::spdlog
            CXX_STANDARD 20
            CUDA_STANDARD 20
        )
        target_compile_definitions(${_name} PRIVATE EIGEN_NO_CUDA)
        target_include_directories(${_name} PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/src/core ${CMAKE_SOURCE_DIR}/src/ccd)
    endif()
    target_compile_definitions(${_name} PRIVATE
        CS_TEST_ASSET_DIR="${CMAKE_SOURCE_DIR}/asset/"
        CS_TEST_CONFIG_DIR="${CMAKE_SOURCE_DIR}/app/config/"
        CS_TEST_OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output/test/"
    )
    # UTF-8 sources (CMakeLists.txt at the root); the test_air_* ones reach no GBK-encoded Cirrus file
    target_compile_options(${_name} PRIVATE ${CS_MSVC_UTF8})
    add_test(NAME ${_name} COMMAND ${_name})
    set_tests_properties(${_name} PROPERTIES TIMEOUT 3600)
    if(_name MATCHES "^test_air_" OR _name STREQUAL "test_stepper_device_newton" OR _name STREQUAL "test_shell_factor_pcg")
        # exit code 77: the test cannot run here (test_air_open_sides without a current kept run; test_stepper_device_newton without
        # the twisting cloth's keyframes when their generator cannot run, Task 15's review M-3; test_shell_factor_pcg likewise, its (d)
        # twist half, Task 7's review M5); ctest reports it skipped
        set_tests_properties(${_name} PROPERTIES SKIP_RETURN_CODE 77)
    endif()
    if(_name STREQUAL "test_air_open_sides")
        # the binary that makes the run the test checks (AERO_RUN_HEAVY=1) and that a kept run must be newer than; label heavy
        if(CS_BUILD_APPS)
            target_compile_definitions(${_name} PRIVATE AIR_RUN_EXE="$<TARGET_FILE:air_run>")
            add_dependencies(${_name} air_run)
        else()
            target_compile_definitions(${_name} PRIVATE AIR_RUN_EXE="")
        endif()
        set_tests_properties(${_name} PROPERTIES LABELS heavy)
    endif()
    if(_name STREQUAL "test_couple_facade_smoke")
        # its case (f) runs the build's cs_run on a coupled scene (the dispatch to the coupled runner); "" without the apps
        if(CS_BUILD_APPS)
            target_compile_definitions(${_name} PRIVATE CS_RUN_EXE="$<TARGET_FILE:cs_run>")
            add_dependencies(${_name} cs_run)
        else()
            target_compile_definitions(${_name} PRIVATE CS_RUN_EXE="")
        endif()
    endif()
    if(_name STREQUAL "test_air_growth_tally")
        # S7 P1 (the controller's ruling of 2026-10-22 on the allocation gate; the review of Task 7, M-2, folded into Task 8): the test
        # counts the allocation calls as aero_run --api-counts does (CUPTI, app/aero_run/api_counts.cpp, the same source), against the
        # air's tally of its high-water growths. CUPTI as app/CMakeLists.txt finds it (test/ is configured before app/), its DLL copied
        # beside the test
        if(TARGET CUDA::cupti)
            target_link_libraries(${_name} PRIVATE CUDA::cupti)
        else()
            find_library(CS_CUPTI_LIB NAMES cupti
                         PATHS "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib/x64" "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib64" NO_DEFAULT_PATH)
            find_path(CS_CUPTI_INCLUDE NAMES cupti.h PATHS "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/include" NO_DEFAULT_PATH)
            if(NOT CS_CUPTI_LIB OR NOT CS_CUPTI_INCLUDE)
                message(FATAL_ERROR "CUPTI not found under ${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI (test_air_growth_tally links it)")
            endif()
            target_link_libraries(${_name} PRIVATE "${CS_CUPTI_LIB}")
            target_include_directories(${_name} PRIVATE "${CS_CUPTI_INCLUDE}")
        endif()
        target_sources(${_name} PRIVATE ${CMAKE_SOURCE_DIR}/app/aero_run/api_counts.cpp)
        target_include_directories(${_name} PRIVATE ${CMAKE_SOURCE_DIR}/app/aero_run)
        file(GLOB _cupti_dlls "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib64/cupti64_*.dll" "${CUDAToolkit_LIBRARY_ROOT}/extras/CUPTI/lib/x64/cupti64_*.dll")
        if(_cupti_dlls)
            add_custom_command(TARGET ${_name} POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different ${_cupti_dlls} $<TARGET_FILE_DIR:${_name}>)
        endif()
    endif()
endforeach()

file(MAKE_DIRECTORY ${CMAKE_SOURCE_DIR}/output/test)
