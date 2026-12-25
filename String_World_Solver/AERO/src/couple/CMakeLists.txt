# aero_couple (S3 §3.6, P7): the coupled step's driver AeroSimulator, its wall operators, the beta rules, the ledger, the test
# air MockAir, the adapter FacadeAir over S2's facade, and the coupled runner (aero_run's, and cs_run's for a scene with "air").
# C++20 and CUDA like cs_device, which it links with cs_host (duo's duo_frame is the precedent), and S2's air_facade, PRIVATE:
# facade_air.cu alone includes air_facade.h (and air_types.h, no Cirrus header: DS §7), and no header of this library includes
# anything of src/air, so a consumer links the air but needs none of its include directories.
file(GLOB AERO_COUPLE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cu)
add_library(aero_couple STATIC ${AERO_COUPLE_SOURCES})
target_include_directories(aero_couple PUBLIC ${CS_SRC_DIR} ${CS_SRC_DIR}/core ${CS_SRC_DIR}/ccd)
target_link_libraries(aero_couple PUBLIC cs_device cs_host PRIVATE air_facade)
# Eigen is host-only here, as in cs_device (src/CMakeLists.txt)
target_compile_definitions(aero_couple PRIVATE EIGEN_NO_CUDA)
target_compile_options(aero_couple PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--extended-lambda>
    $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>
    $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:RelWithDebInfo>>:-lineinfo>   # S7 section 4.4: source lines for Nsight Compute
    ${CS_MSVC_UTF8}   # UTF-8 sources (CMakeLists.txt at the root)
)
set_target_properties(aero_couple PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
    CUDA_RESOLVE_DEVICE_SYMBOLS ON
    CUDA_RUNTIME_LIBRARY Shared
    POSITION_INDEPENDENT_CODE ON
)
target_compile_features(aero_couple PUBLIC cxx_std_20)
