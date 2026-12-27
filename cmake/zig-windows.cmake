# CMake toolchain: Windows x64 programs with Zig (https://ziglang.org) as the C
# and C++ compiler, without Visual Studio.
#
#   cmake -G Ninja -DCMAKE_TOOLCHAIN_FILE=<athrill-device>/cmake/zig-windows.cmake
#         [-DZIG_EXECUTABLE=<zig>] -DATHRILL_DEVICE_YAML_SOURCE_DIR=<libyaml> ...
#
# The programs use the C runtime of Windows (UCRT) and need no other DLL.
set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR AMD64)
# Checks of the compiler configure small projects of their own with this file.
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ZIG_EXECUTABLE)
find_program(ZIG_EXECUTABLE zig DOC "Zig, the C and C++ compiler")
if(NOT ZIG_EXECUTABLE)
  message(FATAL_ERROR "zig was not found: put it on PATH or set ZIG_EXECUTABLE")
endif()
set(CMAKE_C_COMPILER "${ZIG_EXECUTABLE}" cc -target x86_64-windows-gnu)
set(CMAKE_CXX_COMPILER "${ZIG_EXECUTABLE}" c++ -target x86_64-windows-gnu)

# CMake takes one program without arguments for these.
set(_zig_tools "${CMAKE_BINARY_DIR}/zig-tools")
foreach(_tool ar ranlib rc)
  if(CMAKE_HOST_WIN32)
    set(_zig_tool "${_zig_tools}/zig-${_tool}.cmd")
    file(TO_NATIVE_PATH "${ZIG_EXECUTABLE}" _zig_native)
    set(_zig_text "@\"${_zig_native}\" ${_tool} %*\n")
  else()
    set(_zig_tool "${_zig_tools}/zig-${_tool}")
    set(_zig_text "#!/bin/sh\nexec \"${ZIG_EXECUTABLE}\" ${_tool} \"$@\"\n")
  endif()
  file(WRITE "${_zig_tool}" "${_zig_text}")
  if(NOT CMAKE_HOST_WIN32)
    execute_process(COMMAND chmod +x "${_zig_tool}")
  endif()
  string(TOUPPER ${_tool} _zig_name)
  set(ZIG_TOOL_${_zig_name} "${_zig_tool}")
endforeach()
set(CMAKE_AR "${ZIG_TOOL_AR}" CACHE FILEPATH "zig ar")
set(CMAKE_RANLIB "${ZIG_TOOL_RANLIB}" CACHE FILEPATH "zig ranlib")
set(CMAKE_RC_COMPILER "${ZIG_TOOL_RC}" CACHE FILEPATH "zig rc")
