# ============================================================================
# add_cuda_test.cmake
# 
# Provides the add_cu_test function for creating CUDA test executables
# with standard configuration.
# ============================================================================

#[=======================================================================[.rst:
add_cuda_test
-----------

Provides a function to add CUDA test executables with standardized configuration.

.. command:: add_cu_test

  Creates a CUDA test executable with standard configuration::

    add_cu_test(
        <target_name>
        SOURCES <source1> [<source2> ...]
        [LINKS <lib1> [<lib2> ...]]
        [INCLUDES <dir1> [<dir2> ...]]
        [DEFINITIONS <def1> [<def2> ...]]
        [CXX_STANDARD <standard>]
        [CUDA_STANDARD <standard>]
        [CUDA_ARCHITECTURES <arch1> [<arch2> ...]]
        [NO_SEPARABLE_COMPILATION]
        [NO_EIGEN]
    )

  Arguments:
    ``target_name``
      Name of the test executable target

    ``SOURCES``
      List of source files (.cu, .cpp, etc.)

    ``LINKS``
      Optional additional libraries to link (beyond defaults)

    ``INCLUDES``
      Optional additional include directories (beyond defaults)

    ``DEFINITIONS``
      Optional additional compile definitions (beyond defaults)

    ``CXX_STANDARD``
      C++ standard version (default: 17)

    ``CUDA_STANDARD``
      CUDA standard version (default: 17)

    ``CUDA_ARCHITECTURES``
      CUDA architectures to compile for (default: inherited from project)

    ``NO_SEPARABLE_COMPILATION``
      Disable CUDA separable compilation

    ``NO_EIGEN``
      Don't link Eigen3 (useful for pure CUDA tests)

  Default Configuration:
    - Links: Eigen3::Eigen, CUDA::cudart
    - Includes: ${CMAKE_SOURCE_DIR}/src
    - Definitions: 
    - CUDA separable compilation: ON
    - Standards: C++20, CUDA 20

  Example::

    add_cu_test(
        test_my_kernel
        SOURCES test_my_kernel.cu helper.cpp
        LINKS custom_lib
        INCLUDES ${CMAKE_SOURCE_DIR}/include
    )

#]=======================================================================]

function(add_cu_test TARGET_NAME)
    # Parse arguments
    set(options NO_SEPARABLE_COMPILATION NO_EIGEN)
    set(oneValueArgs CXX_STANDARD CUDA_STANDARD)
    set(multiValueArgs SOURCES LINKS INCLUDES DEFINITIONS CUDA_ARCHITECTURES)
    
    cmake_parse_arguments(
        ARG
        "${options}"
        "${oneValueArgs}"
        "${multiValueArgs}"
        ${ARGN}
    )
    
    # Validate required arguments
    if(NOT ARG_SOURCES)
        message(FATAL_ERROR "add_cu_test: SOURCES argument is required for target '${TARGET_NAME}'")
    endif()
    
    # Set defaults
    if(NOT ARG_CXX_STANDARD)
        set(ARG_CXX_STANDARD 20)
    endif()
    
    if(NOT ARG_CUDA_STANDARD)
        set(ARG_CUDA_STANDARD 20)
    endif()
    
    # Create the executable
    add_executable(${TARGET_NAME} ${ARG_SOURCES})
    
    # ========================================================================
    # Link libraries
    # ========================================================================
    set(LINK_LIBS CUDA::cudart)
    
    # Add Eigen3 unless disabled
    if(NOT ARG_NO_EIGEN)
        list(APPEND LINK_LIBS Eigen3::Eigen)
    endif()
    
    # Add user-specified libraries
    if(ARG_LINKS)
        list(APPEND LINK_LIBS ${ARG_LINKS})
    endif()
    
    target_link_libraries(${TARGET_NAME} PRIVATE ${LINK_LIBS})
    
    # ========================================================================
    # CUDA properties
    # ========================================================================
    if(NOT ARG_NO_SEPARABLE_COMPILATION)
        set_target_properties(${TARGET_NAME} PROPERTIES
            CUDA_SEPARABLE_COMPILATION ON
            CUDA_RESOLVE_DEVICE_SYMBOLS ON
        )
    endif()

    # We link CUDA::cudart (the shared runtime) above, but CUDA_RUNTIME_LIBRARY defaults to
    # Static, so MSBuild also pulls cudart_static.lib. Whenever both end up carrying the fatbin
    # registration symbols the link dies with
    #   LNK2005: cudaLaunchKernel already defined in cudart.lib(cudart64_12.dll)
    # Pick one runtime and stick to it; shared matches the CUDA::cudart we link.
    set_target_properties(${TARGET_NAME} PROPERTIES CUDA_RUNTIME_LIBRARY Shared)
    
    # Set CUDA architectures if specified
    if(ARG_CUDA_ARCHITECTURES)
        set_target_properties(${TARGET_NAME} PROPERTIES
            CUDA_ARCHITECTURES "${ARG_CUDA_ARCHITECTURES}"
        )
    endif()
    
    # ========================================================================
    # Include directories
    # ========================================================================
    set(INCLUDE_DIRS ${CMAKE_SOURCE_DIR}/src)
    
    if(ARG_INCLUDES)
        list(APPEND INCLUDE_DIRS ${ARG_INCLUDES})
    endif()
    
    target_include_directories(${TARGET_NAME} PRIVATE ${INCLUDE_DIRS})
    
    # ========================================================================
    # Compile definitions
    # ========================================================================
    set(COMPILE_DEFS)
    
    if(ARG_DEFINITIONS)
        list(APPEND COMPILE_DEFS ${ARG_DEFINITIONS})
    endif()
    
    if(COMPILE_DEFS)
        target_compile_definitions(${TARGET_NAME} PRIVATE ${COMPILE_DEFS})
    endif()
    
    # ========================================================================
    # Standards
    # ========================================================================
    set_property(TARGET ${TARGET_NAME} PROPERTY CXX_STANDARD ${ARG_CXX_STANDARD})
    set_property(TARGET ${TARGET_NAME} PROPERTY CUDA_STANDARD ${ARG_CUDA_STANDARD})
    
    # ========================================================================
    # ========================================================================
  
    
    # ========================================================================
    # Status message
    # ========================================================================
    # message(STATUS "Test executable '${TARGET_NAME}' configured")
    # message(STATUS "  Sources: ${ARG_SOURCES}")
    # message(STATUS "  Links: ${LINK_LIBS}")
    # message(STATUS "  C++ Standard: ${ARG_CXX_STANDARD}, CUDA Standard: ${ARG_CUDA_STANDARD}")
    # if(NOT ARG_NO_SEPARABLE_COMPILATION)
    #     message(STATUS "  CUDA Separable Compilation: ON")
    # endif()
    
endfunction()

