# Injected through CMAKE_PROJECT_contact_solver_INCLUDE; upstream stays unchanged.
include_directories("${CMAKE_CURRENT_LIST_DIR}")
add_executable(h4d_al_describe "${CMAKE_CURRENT_LIST_DIR}/describe.cpp")
target_link_libraries(h4d_al_describe PRIVATE cs_host)
target_compile_features(h4d_al_describe PRIVATE cxx_std_20)
set_target_properties(h4d_al_describe PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
