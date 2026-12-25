# fmt 10.2.1 under nvcc 13: format.h's fractional_part_rounding_thresholds() keeps its eight 32-bit thresholds in a char32_t string
# literal (U"99999a..."), whose code points exceed 0x10FFFF; nvcc 13's front end rejects that ("character value is out of
# range") in every .cu translation unit that reaches fmt through spdlog, where MSVC and nvcc 12 accepted it (fmt 11.1.4 and fmt's
# master of 2026-10 still write it so). The same values as a constexpr array, the function's meaning unchanged. Idempotent:
# FetchContent's PATCH_COMMAND runs it at population, and it may be run again by hand
# (cmake -DFMT_SRC=<dir> -P ext/patch_fmt.cmake). 2026-10-22, CUDA 13.4. The texts are bracket arguments: no escapes.
if(NOT FMT_SRC)
    message(FATAL_ERROR "patch_fmt.cmake: -DFMT_SRC=<fmt source dir>")
endif()
set(_f "${FMT_SRC}/include/fmt/format.h")
file(READ "${_f}" _text)
string(FIND "${_text}" "ext/patch_fmt.cmake" _done)
if(NOT _done EQUAL -1)
    message(STATUS "patch_fmt.cmake: ${_f} already patched")
    return()
endif()
set(_old [=[  return U"\x9999999a\x828f5c29\x80418938\x80068db9\x8000a7c6\x800010c7"
         U"\x800001ae\x8000002b"[index];]=])
set(_new [=[  // aero_solver (ext/patch_fmt.cmake): the same thresholds as an array; nvcc 13 rejects the char32_t literal they were kept in
  constexpr uint32_t thresholds[] = {0x9999999a, 0x828f5c29, 0x80418938, 0x80068db9, 0x8000a7c6, 0x800010c7, 0x800001ae, 0x8000002b};
  return thresholds[index];]=])
string(FIND "${_text}" "${_old}" _at)
if(_at EQUAL -1)
    message(FATAL_ERROR "patch_fmt.cmake: the literal was not found in ${_f} (another fmt version, or CRLF line ends?)")
endif()
string(REPLACE "${_old}" "${_new}" _text "${_text}")
file(WRITE "${_f}" "${_text}")
message(STATUS "patch_fmt.cmake: ${_f} patched")
