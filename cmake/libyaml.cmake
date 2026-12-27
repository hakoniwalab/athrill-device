# libyaml from a checkout of https://github.com/yaml/libyaml, as a static
# library. Its own CMakeLists.txt also has install rules and tests, and asks
# for a CMake policy version that CMake 4 no longer has.
get_filename_component(_yaml_dir "${ATHRILL_DEVICE_YAML_SOURCE_DIR}" ABSOLUTE)
if(NOT EXISTS "${_yaml_dir}/include/yaml.h")
  message(FATAL_ERROR "no libyaml checkout at ATHRILL_DEVICE_YAML_SOURCE_DIR (${_yaml_dir})")
endif()
file(STRINGS "${_yaml_dir}/CMakeLists.txt" _yaml_version REGEX "^set *\\(YAML_VERSION_(MAJOR|MINOR|PATCH) +[0-9]+\\)")
string(REGEX MATCHALL "[0-9]+" _yaml_version "${_yaml_version}")
list(LENGTH _yaml_version _yaml_version_parts)
if(NOT _yaml_version_parts EQUAL 3)
  message(FATAL_ERROR "no version in ${_yaml_dir}/CMakeLists.txt")
endif()
list(GET _yaml_version 0 _yaml_major)
list(GET _yaml_version 1 _yaml_minor)
list(GET _yaml_version 2 _yaml_patch)

add_library(athrill_device_yaml STATIC
  "${_yaml_dir}/src/api.c" "${_yaml_dir}/src/dumper.c" "${_yaml_dir}/src/emitter.c" "${_yaml_dir}/src/loader.c"
  "${_yaml_dir}/src/parser.c" "${_yaml_dir}/src/reader.c" "${_yaml_dir}/src/scanner.c" "${_yaml_dir}/src/writer.c")
target_include_directories(athrill_device_yaml SYSTEM PUBLIC "$<BUILD_INTERFACE:${_yaml_dir}/include>")
target_compile_definitions(athrill_device_yaml
  PUBLIC YAML_DECLARE_STATIC
  PRIVATE YAML_VERSION_MAJOR=${_yaml_major} YAML_VERSION_MINOR=${_yaml_minor} YAML_VERSION_PATCH=${_yaml_patch}
    YAML_VERSION_STRING="${_yaml_major}.${_yaml_minor}.${_yaml_patch}")
# athrill_device_bus and the sensor device are shared libraries.
set_target_properties(athrill_device_yaml PROPERTIES POSITION_INDEPENDENT_CODE ON C_VISIBILITY_PRESET hidden)
message(STATUS "libyaml: ${_yaml_major}.${_yaml_minor}.${_yaml_patch} from ${_yaml_dir}")
