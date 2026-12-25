# This include is scoped to the external contact_solver build.
function(add_segment_driver)
    add_executable(cs_segments "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/segments.cpp")
    target_link_libraries(cs_segments PRIVATE contact_solver nlohmann_json::nlohmann_json spdlog::spdlog)
    target_compile_features(cs_segments PRIVATE cxx_std_20)
endfunction()
cmake_language(DEFER CALL add_segment_driver)
