cmake_minimum_required(VERSION 3.20)

# Hakoniwa sensor device for Athrill (a Devicetree model plugin).
project(hako-athrill-sensor-device LANGUAGES C)
find_package(Threads REQUIRED)
set(HAKO_ROBOT_RUNTIME_INCLUDE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../hakoniwa-robot-runtime/include"
  CACHE PATH "Robot Runtime headers")
if(EXISTS "${HAKO_ROBOT_RUNTIME_INCLUDE_DIR}/hakoniwa/robot_runtime/embedded/state.h")
  set(HAKO_SENSOR_DEVICE_SNAPSHOT ON)
else()
  set(HAKO_SENSOR_DEVICE_SNAPSHOT OFF)
endif()
message(STATUS "In-process aircraft snapshots: ${HAKO_SENSOR_DEVICE_SNAPSHOT}")

# The Athrill headers are C11 with GNU extensions. GCC 15 defaults to C23, where
# bool is a keyword and Athrill's std_types.h typedef no longer compiles.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

option(HAKO_SENSOR_DEVICE_BUILD_INPROC
  "Build the sensor device with a Hakoniwa Drone aircraft in process" OFF)
option(HAKO_SENSOR_DEVICE_BUILD_INPROC_MOTOR
  "Also build libhako_sensor_device_inproc_motor: the in-process link that gives the aircraft's motor state (rotor rpm, current, voltage) to the ESC; needs a Drone tree with IAirCraft::get_rotor_status"
  OFF)
set(HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION "" CACHE STRING "Name of the linked aircraft extension")
set(HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES "" CACHE STRING "Libraries of the linked aircraft extension")
if(NOT HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION STREQUAL "" OR
   NOT HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES STREQUAL "")
  if(NOT HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION MATCHES "^[A-Za-z_][A-Za-z_0-9]*$" OR
     HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES STREQUAL "")
    message(FATAL_ERROR "Set HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION to one name and supply HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES")
  endif()
endif()

# Keep the legacy EXDEV entry point until the EXDEV deprecation gate.  The
# same shared library also exports the Devicetree model-plugin entry point.
set(ATHRILL_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../athrill"
    CACHE PATH "Athrill core source tree (toppers/athrill v3.0.0 or later)")
get_filename_component(ATHRILL_SOURCE_DIR "${ATHRILL_SOURCE_DIR}" ABSOLUTE)
set(ATHRILL_SRC_DIR "${ATHRILL_SOURCE_DIR}/src")
if(NOT EXISTS "${ATHRILL_SRC_DIR}/inc/athrill_exdev.h")
  message(FATAL_ERROR "Athrill EXDEV headers not found under ${ATHRILL_SOURCE_DIR}")
endif()
set(ATHRILL_ADDRESS_WIDTH "" CACHE STRING
    "Required address width of the athrill3 that loads the EXDEV library (32 or 64)")
set_property(CACHE ATHRILL_ADDRESS_WIDTH PROPERTY STRINGS 32 64)
if(NOT ATHRILL_ADDRESS_WIDTH STREQUAL "32" AND
   NOT ATHRILL_ADDRESS_WIDTH STREQUAL "64")
  message(FATAL_ERROR
    "Set ATHRILL_ADDRESS_WIDTH to the loading athrill3 bus width "
    "(32 for athrill-target-stm32, 64 for athrill-target-riscv)")
endif()

function(configure_hako_dual_abi_target target)
  target_link_libraries(${target} PRIVATE Threads::Threads)
  target_link_libraries(${target} PRIVATE hako_sensor_device_core)
  # Athrill's headers are for the C sources only.
  set(athrill_c_includes
    "${ATHRILL_SRC_DIR}/inc"
    "${ATHRILL_SRC_DIR}/lib"
    "${ATHRILL_SRC_DIR}/cpu"
    "${ATHRILL_SRC_DIR}/device/mpu"
    "${ATHRILL_SRC_DIR}/device/peripheral/serial/fifo")
  if(WIN32)
    # Athrill's POSIX header stand-ins (unistd.h, sys/time.h).
    list(APPEND athrill_c_includes "${ATHRILL_SRC_DIR}/osdep/windows/include")
  endif()
  if(CMAKE_GENERATOR MATCHES "Visual Studio")
    # Visual Studio generators cannot give $<COMPILE_LANGUAGE:C> include directories to the C
    # files of a target that also has C++ files, so put them on the C sources themselves.
    get_target_property(target_sources ${target} SOURCES)
    foreach(source IN LISTS target_sources)
      if(source MATCHES "\\.c$")
        set_property(SOURCE "${source}" APPEND PROPERTY INCLUDE_DIRECTORIES ${athrill_c_includes})
      endif()
    endforeach()
  else()
    foreach(dir IN LISTS athrill_c_includes)
      target_include_directories(${target} PRIVATE "$<$<COMPILE_LANGUAGE:C>:${dir}>")
    endforeach()
  endif()
  target_compile_definitions(${target} PRIVATE
    ATHRILL_EXT_DEVICE $<$<NOT:$<PLATFORM_ID:Windows>>:OS_LINUX> ATHRILL_ADDRESS_WIDTH=${ATHRILL_ADDRESS_WIDTH})
  if(APPLE AND "${ARGN}" STREQUAL "")
    # Athrill supplies the EXDEV callbacks to a library loaded with dlopen.
    target_link_options(${target} PRIVATE -undefined dynamic_lookup)
  endif()
endfunction()

# The register behaviour, without Athrill (also used by tests).
add_library(hako_sensor_device_core STATIC src/hako_sensor_device.c)
target_include_directories(hako_sensor_device_core PUBLIC src include)
set_target_properties(hako_sensor_device_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Hakoniwa core (polling asset API) and the PDU C types.
find_package(hakoniwa-core CONFIG REQUIRED)
set(HAKO_PDU_REGISTRY_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../hakoniwa-pdu-registry"
    CACHE PATH "hakoniwa-pdu-registry source tree")

# Explicit plugin for compatible hakoniwa,sensor-device.
add_library(hako_sensor_device SHARED
  src/hako_sensor_device_model.c
  src/hako_sensor_history.c
  src/hako_sensor_registers_model.c
  src/hako_sensor_instance_model.c
  src/hako_sensor_device_exdev.c
  src/hako_sensor_device_link.c
  src/hako_sensor_device_link_mavlink.c)
target_include_directories(hako_sensor_device PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}/../../include"
  "${CMAKE_CURRENT_LIST_DIR}/include"
  "${HAKO_PDU_REGISTRY_DIR}/pdu/types")
target_link_libraries(hako_sensor_device PRIVATE hakoniwa-core::shakoc)
target_compile_definitions(hako_sensor_device PRIVATE
  ATHRILL_DEVICE_STANDALONE_TYPES)
configure_hako_dual_abi_target(hako_sensor_device)
set_target_properties(hako_sensor_device PROPERTIES C_VISIBILITY_PRESET hidden)

if(HAKO_SENSOR_DEVICE_BUILD_INPROC)
  enable_language(CXX)
  set(HAKO_DRONE_ROOT "" CACHE PATH "Hakoniwa Drone v5 release root")
  set(HAKO_DRONE_SOURCE_DIR "" CACHE PATH
      "Matching Drone source tree (header fallback for files omitted from the v5 release)")
  if(NOT EXISTS "${HAKO_DRONE_ROOT}/include/service/aircraft/iaircraft_service_container.hpp")
    message(FATAL_ERROR "Set HAKO_DRONE_ROOT to the unpacked Hakoniwa Drone v5 release")
  endif()
  # From v5.2.0 the public headers compile on their own (with glm and nlohmann/json), so the
  # source tree is optional: empty means the release root itself (the hakoniwa-drone-core checkout).
  if(NOT HAKO_DRONE_SOURCE_DIR)
    set(HAKO_DRONE_SOURCE_DIR "${HAKO_DRONE_ROOT}")
  endif()
  if(NOT EXISTS "${HAKO_DRONE_SOURCE_DIR}/include/aircraft/interfaces/rotor_count.hpp")
    message(FATAL_ERROR "HAKO_DRONE_SOURCE_DIR (or HAKO_DRONE_ROOT) needs the Drone v5.2.0 or later public headers")
  endif()
  # Look for nlohmann/json in the Drone source tree and on CMAKE_PREFIX_PATH.
  find_path(HAKO_NLOHMANN_JSON_INCLUDE_DIR nlohmann/json.hpp
    HINTS "${HAKO_DRONE_SOURCE_DIR}/thirdparty/nolman/single_include"
    DOC "Include directory containing nlohmann/json.hpp")
  if(NOT HAKO_NLOHMANN_JSON_INCLUDE_DIR)
    message(FATAL_ERROR "nlohmann/json.hpp not found: set HAKO_NLOHMANN_JSON_INCLUDE_DIR")
  endif()
  # The Drone tree names its MuJoCo version; the release archive must bring the same one.
  if(NOT WIN32)
    set(HAKO_DRONE_MUJOCO_VERSION_FILE "${HAKO_DRONE_SOURCE_DIR}/MUJOCO_VERSION.txt")
    if(NOT EXISTS "${HAKO_DRONE_MUJOCO_VERSION_FILE}")
      message(FATAL_ERROR "MuJoCo version file not found: ${HAKO_DRONE_MUJOCO_VERSION_FILE}")
    endif()
    file(READ "${HAKO_DRONE_MUJOCO_VERSION_FILE}" HAKO_DRONE_MUJOCO_VERSION)
    string(STRIP "${HAKO_DRONE_MUJOCO_VERSION}" HAKO_DRONE_MUJOCO_VERSION)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${HAKO_DRONE_MUJOCO_VERSION_FILE}")
  endif()
  if(APPLE)
    set(HAKO_DRONE_PLATFORM_DIR "${HAKO_DRONE_ROOT}/mac")
    set(HAKO_DRONE_SERVICE_LIBRARY "${HAKO_DRONE_PLATFORM_DIR}/libhako_service_c.dylib")
    set(HAKO_DRONE_MUJOCO_LIBRARY "${HAKO_DRONE_PLATFORM_DIR}/libmujoco.${HAKO_DRONE_MUJOCO_VERSION}.dylib")
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # lnx.zip: the release's shared libraries carry RUNPATH $ORIGIN; the Hakoniwa core libraries they
    # need (libassets, libconductor, libshakoc) are not in lnx.zip and come from the core install
    # (LD_LIBRARY_PATH at run time, e.g. the Business Pack Foundation's lib).
    set(HAKO_DRONE_PLATFORM_DIR "${HAKO_DRONE_ROOT}/lnx")
    set(HAKO_DRONE_SERVICE_LIBRARY "${HAKO_DRONE_PLATFORM_DIR}/libhako_service_c.so")
    set(HAKO_DRONE_MUJOCO_LIBRARY "${HAKO_DRONE_PLATFORM_DIR}/libmujoco.so.${HAKO_DRONE_MUJOCO_VERSION}")
  elseif(WIN32)
    set(HAKO_DRONE_PLATFORM_DIR "${HAKO_DRONE_ROOT}/win")
    set(HAKO_DRONE_SERVICE_LIBRARY "${HAKO_DRONE_PLATFORM_DIR}/hako_service_c.dll")
    set(HAKO_DRONE_SERVICE_IMPLIB "${HAKO_DRONE_PLATFORM_DIR}/hako_service_c.lib")
    set(HAKO_DRONE_MUJOCO_LIBRARY "${HAKO_DRONE_PLATFORM_DIR}/mujoco.dll")
    if(NOT EXISTS "${HAKO_DRONE_SERVICE_IMPLIB}")
      message(FATAL_ERROR "Hakoniwa Drone import library not found: ${HAKO_DRONE_SERVICE_IMPLIB}. Use the republished v5.2.0 win.zip or later.")
    endif()
  else()
    message(FATAL_ERROR "The in-process build supports the macOS (mac.zip), Linux (lnx.zip), and Windows (win.zip) releases")
  endif()
  foreach(library "${HAKO_DRONE_SERVICE_LIBRARY}" "${HAKO_DRONE_MUJOCO_LIBRARY}")
    if(NOT EXISTS "${library}")
      message(FATAL_ERROR "Hakoniwa Drone release library not found: ${library}. Unpack the release archive that matches HAKO_DRONE_ROOT.")
    endif()
  endforeach()

  # The sensor host (athrill-device#129): the vehicle's true motion read each physics step and
  # made into sensor truths with hakoniwa-sensor-adapter's host helpers. Needs a Drone tree with
  # IAirCraft::get_rotor_vibration and DroneConfig::setSimTimeStep.
  option(HAKO_SENSOR_DEVICE_SENSOR_HOST "In process: the sensor host from the vehicle's true motion" OFF)
  set(HAKONIWA_SENSOR_ADAPTER_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../hakoniwa-sensor-adapter"
      CACHE PATH "hakoniwa-sensor-adapter source tree (host helpers)")
  if(HAKO_SENSOR_DEVICE_SENSOR_HOST AND
     NOT EXISTS "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp")
    message(FATAL_ERROR "HAKO_SENSOR_DEVICE_SENSOR_HOST needs HAKONIWA_SENSOR_ADAPTER_DIR with src/host/implementation_loader.cpp (hakoniwa-sensor-adapter 1cc826b or later)")
  endif()
  # The adapters' implementations built into the plugin for the sensor instances, chosen by
  # name in HAKO_SENSOR_DEVICE_SENSORS, as are the shared libraries that file lists:
  # "airsim" from hakoniwa-sensor-adapter-airsim (MIT, Boost headers).
  set(HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR "" CACHE PATH
      "hakoniwa-sensor-adapter-airsim source tree: the \"airsim\" adapters (empty: not built in)")
  if(HAKO_SENSOR_DEVICE_SENSOR_HOST AND HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR)
    if(NOT EXISTS "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/airsim_implementation.cpp")
      message(FATAL_ERROR "HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR has no src/airsim_implementation.cpp")
    endif()
    find_package(Boost REQUIRED)
  endif()
  # Implementations built elsewhere, linked in by name: HAKO_SENSOR_DEVICE_IMPLEMENTATIONS lists the
  # names (each defines HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(name)), and
  # HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIBRARIES the libraries that hold them, built with the same
  # compiler and position-independent.
  set(HAKO_SENSOR_DEVICE_IMPLEMENTATIONS "" CACHE STRING "adapter implementations linked in (names)")
  set(HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIBRARIES "" CACHE STRING "libraries of those implementations")
  set(HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST "")
  foreach(name IN LISTS HAKO_SENSOR_DEVICE_IMPLEMENTATIONS)
    string(APPEND HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST "HAKO_SENSOR_DEVICE_IMPLEMENTATION(${name})")
  endforeach()

  function(configure_hako_inproc_target target)
    target_link_libraries(${target} PRIVATE Threads::Threads)
    if(NOT "${ARGN}" STREQUAL "")
      target_compile_definitions(${target} PRIVATE "HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME=${ARGN}")
      if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_options(${target} PRIVATE "LINKER:--no-undefined")
      endif()
    endif()
    if(APPLE)
      target_link_libraries(${target} PRIVATE "${HAKO_DRONE_SERVICE_LIBRARY}")
    elseif(WIN32)
      target_link_libraries(${target} PRIVATE "${HAKO_DRONE_SERVICE_IMPLIB}")
    else()
      # by name, so the plugin needs libhako_service_c.so and finds the copy beside it ($ORIGIN)
      target_link_directories(${target} PRIVATE "${HAKO_DRONE_PLATFORM_DIR}")
      target_link_libraries(${target} PRIVATE hako_service_c)
      set_property(TARGET ${target} APPEND PROPERTY BUILD_RPATH "$ORIGIN")
    endif()
    target_include_directories(${target} PRIVATE
      "${HAKO_DRONE_ROOT}/include"
      "${HAKO_DRONE_SOURCE_DIR}/include"
      "${HAKO_DRONE_SOURCE_DIR}/include/aircraft/interfaces"
      "${HAKO_DRONE_SOURCE_DIR}/src"
      "${HAKO_NLOHMANN_JSON_INCLUDE_DIR}"
      "${HAKO_DRONE_SOURCE_DIR}/thirdparty/glm"
      "${HAKO_PDU_REGISTRY_DIR}/pdu/types")
    target_compile_features(${target} PRIVATE cxx_std_17)
    target_compile_definitions(${target} PRIVATE HAKO_ENABLE_SENSOR_MODEL_V2
      $<IF:$<BOOL:$<TARGET_PROPERTY:HAKO_PHYSICS>>,HAKO_SENSOR_DEVICE_PHYSICS,HAKO_SENSOR_DEVICE_DRONE>)
    if(MSVC)
      target_compile_options(${target} PRIVATE /utf-8)
    endif()
    if(HAKO_SENSOR_DEVICE_SENSOR_HOST)
      target_sources(${target} PRIVATE src/hako_sensor_host_runtime.cpp
        "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_host.cpp"
        "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_log.cpp"
        "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp")
      target_include_directories(${target} PRIVATE "${HAKONIWA_SENSOR_ADAPTER_DIR}/include")
      target_link_libraries(${target} PRIVATE ${CMAKE_DL_LIBS})
      target_compile_definitions(${target} PRIVATE HAKO_SENSOR_DEVICE_SENSOR_HOST)
      if(HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR)
        target_sources(${target} PRIVATE
          "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_imu_adapter.cpp"
          "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_gps_adapter.cpp"
          "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_baro_adapter.cpp"
          "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_mag_adapter.cpp"
          "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/airsim_implementation.cpp")
        target_include_directories(${target} PRIVATE
          "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/include" ${Boost_INCLUDE_DIRS})
        target_compile_definitions(${target} PRIVATE HAKO_SENSOR_DEVICE_WITH_AIRSIM)
      endif()
      if(HAKO_SENSOR_DEVICE_IMPLEMENTATIONS)
        target_compile_definitions(${target} PRIVATE
          "HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST=${HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST}")
        target_link_libraries(${target} PRIVATE ${HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIBRARIES})
      endif()
    endif()
    # Keep both runtime libraries beside each consumer. macOS and Linux resolve them via
    # @loader_path and $ORIGIN, respectively. Athrill on Windows needs the Drone win/ directory on PATH.
    add_custom_command(TARGET ${target} POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${HAKO_DRONE_SERVICE_LIBRARY}" "$<TARGET_FILE_DIR:${target}>"
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${HAKO_DRONE_MUJOCO_LIBRARY}" "$<TARGET_FILE_DIR:${target}>")
  endfunction()

  add_library(hako_sensor_device_inproc SHARED
    src/hako_sensor_device_model.c
    src/hako_sensor_physics_module.c
    src/hako_sensor_history.c
    src/hako_sensor_registers_model.c
    src/hako_sensor_instance_model.c
    src/hako_sensor_device_exdev.c
    src/hako_sensor_period_check.c
    src/hako_sensor_device_link_inproc.cpp
    src/hako_sensor_device_link_mavlink.c)
  target_include_directories(hako_sensor_device_inproc PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../include"
    "${CMAKE_CURRENT_LIST_DIR}/include")
  if(NOT HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION STREQUAL "")
    target_link_libraries(hako_sensor_device_inproc PRIVATE ${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES})
  endif()
  configure_hako_inproc_target(hako_sensor_device_inproc "${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION}")
  target_compile_definitions(hako_sensor_device_inproc PRIVATE
    HAKO_SENSOR_DEVICE_INPROC ATHRILL_DEVICE_STANDALONE_TYPES)
  configure_hako_dual_abi_target(hako_sensor_device_inproc "${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION}")
  set_target_properties(hako_sensor_device_inproc PROPERTIES
    C_VISIBILITY_PRESET hidden CXX_VISIBILITY_PRESET hidden)

  if(HAKO_SENSOR_DEVICE_BUILD_INPROC_MOTOR)
    # The same in-process link, also offering the aircraft's motor state
    # (ABI 1.21 motor_status) to an ESC: a separate binary, so the existing
    # in-process plugin stays as it is.
    add_library(hako_sensor_device_inproc_motor SHARED
      src/hako_sensor_device_model.c
      src/hako_sensor_physics_module.c
      src/hako_sensor_history.c
      src/hako_sensor_registers_model.c
      src/hako_sensor_instance_model.c
      src/hako_sensor_device_exdev.c
      src/hako_sensor_period_check.c
      src/hako_sensor_device_link_inproc.cpp
      src/hako_sensor_device_link_mavlink.c
      src/hako_sensor_device_publish.cpp
      src/hako_sensor_rotor_fault.c)
    # writes Hakoniwa PDUs through Athrill's asset (athrill3 --hakoniwa)
    target_link_libraries(hako_sensor_device_inproc_motor PRIVATE hakoniwa-core::shakoc)
    target_include_directories(hako_sensor_device_inproc_motor PRIVATE
      "${CMAKE_CURRENT_LIST_DIR}/../../include"
      "${CMAKE_CURRENT_LIST_DIR}/include")
    if(NOT HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION STREQUAL "")
      target_link_libraries(hako_sensor_device_inproc_motor PRIVATE ${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES})
    endif()
    configure_hako_inproc_target(hako_sensor_device_inproc_motor "${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION}")
    target_compile_definitions(hako_sensor_device_inproc_motor PRIVATE
      HAKO_SENSOR_DEVICE_INPROC HAKO_SENSOR_DEVICE_MOTOR_STATUS ATHRILL_DEVICE_STANDALONE_TYPES)
    configure_hako_dual_abi_target(hako_sensor_device_inproc_motor "${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION}")
    set_target_properties(hako_sensor_device_inproc_motor PROPERTIES
      C_VISIBILITY_PRESET hidden CXX_VISIBILITY_PRESET hidden)
  endif()

  if(HAKO_SENSOR_DEVICE_SNAPSHOT)
    set(snapshot_targets hako_sensor_device_inproc)
    if(TARGET hako_sensor_device_inproc_motor)
      list(APPEND snapshot_targets hako_sensor_device_inproc_motor)
      set(state_plugin hako_sensor_device_inproc_motor)
    else()
      set(state_plugin hako_sensor_device_inproc)
    endif()
    add_executable(hako_sensor_inproc_state_test test/hako_sensor_inproc_state_test.cpp)
    target_compile_features(hako_sensor_inproc_state_test PRIVATE cxx_std_17)
    target_compile_definitions(hako_sensor_inproc_state_test PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(hako_sensor_inproc_state_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../../include")
    target_link_libraries(hako_sensor_inproc_state_test PRIVATE ${state_plugin})
    if(APPLE)
      target_link_options(hako_sensor_inproc_state_test PRIVATE -undefined dynamic_lookup)
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
      target_link_options(hako_sensor_inproc_state_test PRIVATE -Wl,--allow-shlib-undefined)
    endif()
    foreach(target IN LISTS snapshot_targets)
      target_sources(${target} PRIVATE src/hako_runtime_state.c src/hako_sensor_physics_state.c
        ../../src/models/input_list.c)
      target_compile_definitions(${target} PRIVATE HAKO_SENSOR_DEVICE_SNAPSHOT)
      target_include_directories(${target} PRIVATE "${HAKO_ROBOT_RUNTIME_INCLUDE_DIR}")
      target_link_libraries(${target} PRIVATE ${CMAKE_DL_LIBS})
    endforeach()
    target_compile_definitions(hako_sensor_inproc_state_test PRIVATE HAKO_SENSOR_DEVICE_SNAPSHOT)
    target_include_directories(hako_sensor_inproc_state_test PRIVATE "${HAKO_ROBOT_RUNTIME_INCLUDE_DIR}")
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
      enable_testing()
      set(link_source hako_sensor_device_link_inproc.cpp)
      set(link_includes src include ../../include "${HAKO_ROBOT_RUNTIME_INCLUDE_DIR}"
        "${HAKO_DRONE_ROOT}/include" "${HAKO_DRONE_SOURCE_DIR}/include"
        "${HAKO_DRONE_SOURCE_DIR}/include/aircraft/interfaces" "${HAKO_DRONE_SOURCE_DIR}/src"
        "${HAKO_NLOHMANN_JSON_INCLUDE_DIR}" "${HAKO_DRONE_SOURCE_DIR}/thirdparty/glm"
        "${HAKO_PDU_REGISTRY_DIR}/pdu/types")
      list(TRANSFORM link_includes PREPEND "-I")
      set(link_flags)
      if(HAKO_SENSOR_DEVICE_SENSOR_HOST)
        list(APPEND link_flags -DHAKO_SENSOR_DEVICE_SENSOR_HOST "-I${HAKONIWA_SENSOR_ADAPTER_DIR}/include")
      endif()
      if(HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION)
        list(APPEND link_flags "-DHAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME=${HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION}")
      endif()
      add_test(NAME state-fields-inproc
        COMMAND "${Python3_EXECUTABLE}" -B ../../tools/state_fields.py "src/${link_source}" ../../src/models/input_list.c
          ${link_includes} -DATHRILL_DEVICE_STANDALONE_TYPES -DHAKO_ENABLE_SENSOR_MODEL_V2
          -DHAKO_SENSOR_DEVICE_DRONE -DHAKO_SENSOR_DEVICE_INPROC -DHAKO_SENSOR_DEVICE_MOTOR_STATUS
          -DHAKO_SENSOR_DEVICE_SNAPSHOT ${link_flags}
          --root ${link_source} hako_sensor_link_state_parts AircraftWorld
          --root ${link_source} link_fields InProcessLink
          --root ${link_source} motor_list HakoMotorStatusSample
          --root ${link_source} InProcessMavLinkService::fields InProcessMavLinkService
        WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}")
      set_tests_properties(state-fields-inproc PROPERTIES SKIP_RETURN_CODE 77)
    endif()
  endif()

  if(HAKO_SENSOR_DEVICE_SENSOR_HOST AND HAKO_SENSOR_DEVICE_BUILD_INPROC_MOTOR)
    # Hakoniwa Drone's physics behind the common interface (src/hako_physics.hpp); every value of a
    # sensor comes from the sensor instances (docs/physics-interface.md).
    add_library(hako_sensor_device_drone SHARED
      src/hako_sensor_device_model.c
      src/hako_sensor_physics_module.c
      src/hako_sensor_history.c
      src/hako_sensor_registers_model.c
      src/hako_sensor_instance_model.c
      src/hako_sensor_device_exdev.c
      src/hako_sensor_period_check.c
      src/hako_lidar_host.cpp
      src/hako_sensor_device_link_physics.cpp
      ../hakoniwa-drone/src/hakoniwa_drone_physics.cpp
      src/hako_sensor_device_publish.cpp
      src/hako_sensor_rotor_fault.c)
    set_target_properties(hako_sensor_device_drone PROPERTIES HAKO_PHYSICS ON
      C_VISIBILITY_PRESET hidden CXX_VISIBILITY_PRESET hidden)
    target_link_libraries(hako_sensor_device_drone PRIVATE hakoniwa-core::shakoc)
    target_include_directories(hako_sensor_device_drone PRIVATE
      "${CMAKE_CURRENT_LIST_DIR}/../../include" "${CMAKE_CURRENT_LIST_DIR}/include" src)
    configure_hako_inproc_target(hako_sensor_device_drone)
    target_compile_definitions(hako_sensor_device_drone PRIVATE
      HAKO_SENSOR_DEVICE_INPROC HAKO_SENSOR_DEVICE_MOTOR_STATUS HAKO_SENSOR_DEVICE_WITH_REFERENCE
      ATHRILL_DEVICE_STANDALONE_TYPES)
    target_sources(hako_sensor_device_drone PRIVATE
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/reference/reference_implementation.cpp")
    if(NOT WIN32)
      # the version of the world that a LiDAR's rays get
      target_link_libraries(hako_sensor_device_drone PRIVATE "${HAKO_DRONE_MUJOCO_LIBRARY}")
    endif()
    configure_hako_dual_abi_target(hako_sensor_device_drone)
  endif()

  add_executable(hako_sensor_inproc_test
    test/hako_sensor_inproc_test.cpp
    src/hako_sensor_period_check.c
    src/hako_sensor_device_link_inproc.cpp
    src/hako_sensor_device_link_mavlink.c)
  target_include_directories(hako_sensor_inproc_test PRIVATE src include)
  configure_hako_inproc_target(hako_sensor_inproc_test)

  add_executable(hako_sensor_aircraft_extension_test
    test/hako_sensor_aircraft_extension_test.cpp
    src/hako_sensor_device_model.c
    src/hako_sensor_physics_module.c
    src/hako_sensor_history.c
    src/hako_sensor_registers_model.c
    src/hako_sensor_instance_model.c
    src/hako_sensor_period_check.c
    src/hako_sensor_device_link_inproc.cpp
    src/hako_sensor_device_link_mavlink.c)
  target_compile_definitions(hako_sensor_aircraft_extension_test PRIVATE
    HAKO_SENSOR_DEVICE_INPROC ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(hako_sensor_aircraft_extension_test PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../include" src include)
  target_link_libraries(hako_sensor_aircraft_extension_test PRIVATE hako_sensor_device_core)
  configure_hako_inproc_target(hako_sensor_aircraft_extension_test fixture)

  add_executable(hako_sensor_hakoniwa_test
    test/hako_sensor_inproc_test.cpp
    src/hako_sensor_device_link.c
    src/hako_sensor_device_link_mavlink.c)
  target_link_libraries(hako_sensor_hakoniwa_test PRIVATE hakoniwa-core::shakoc)
  target_include_directories(hako_sensor_hakoniwa_test PRIVATE
    src include "${HAKO_PDU_REGISTRY_DIR}/pdu/types")
  target_compile_features(hako_sensor_hakoniwa_test PRIVATE cxx_std_17)
endif()

# Gazebo's physics (gz-sim in process, board/gazebo) behind the common interface; the sensor host makes
# the chips' values (docs/physics-interface.md). No Hakoniwa Drone libraries; needs gz-sim 10 on CMAKE_PREFIX_PATH.
option(HAKO_SENSOR_DEVICE_BUILD_GAZEBO "Also build libhako_sensor_device_gz (gz-sim in process)" OFF)
if(HAKO_SENSOR_DEVICE_BUILD_GAZEBO)
  enable_language(CXX)
  find_package(gz-sim 10 REQUIRED)
  set(HAKONIWA_SENSOR_ADAPTER_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../hakoniwa-sensor-adapter"
      CACHE PATH "hakoniwa-sensor-adapter source tree (host helpers)")
  if(NOT EXISTS "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp")
    message(FATAL_ERROR "HAKO_SENSOR_DEVICE_BUILD_GAZEBO needs HAKONIWA_SENSOR_ADAPTER_DIR with src/host/implementation_loader.cpp (hakoniwa-sensor-adapter 1cc826b or later)")
  endif()
  set(HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../hakoniwa-sensor-adapter-airsim"
      CACHE PATH "hakoniwa-sensor-adapter-airsim source tree: the \"airsim\" adapters (empty: not built in)")
  if(HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR)
    # the headers next to gz-sim (CMAKE_PREFIX_PATH), not a system Boost whose include directory
    # would also put another protobuf's headers before gz-msgs' own
    set(Boost_NO_BOOST_CMAKE ON)
    find_package(Boost REQUIRED)
  endif()
  find_path(HAKO_NLOHMANN_JSON_INCLUDE_DIR nlohmann/json.hpp REQUIRED)
  add_library(hako_sensor_device_gz SHARED
    src/hako_sensor_device_model.c
    src/hako_sensor_physics_module.c
    src/hako_sensor_history.c
    src/hako_sensor_registers_model.c
    src/hako_sensor_instance_model.c
    src/hako_sensor_device_exdev.c
    src/hako_sensor_period_check.c
    src/hako_sensor_host_runtime.cpp
    src/hako_lidar_host.cpp
    src/hako_sensor_device_link_physics.cpp
    ../gazebo/src/gazebo_physics.cpp
    "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/reference/reference_implementation.cpp"
    "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_host.cpp"
    "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_log.cpp"
    "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp"
    # the vehicle's pose for Hakoniwa viewers when athrill3 runs as a Hakoniwa asset
    # (HAKO_SENSOR_DEVICE_PUBLISH_ASSET), as the in-process motor-status build does
    src/hako_sensor_device_publish.cpp
    src/hako_sensor_rotor_fault.c)
  target_include_directories(hako_sensor_device_gz PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../../include"
    "${CMAKE_CURRENT_LIST_DIR}/include"
    src
    "${HAKO_NLOHMANN_JSON_INCLUDE_DIR}"
    "${HAKONIWA_SENSOR_ADAPTER_DIR}/include"
    "${HAKO_PDU_REGISTRY_DIR}/pdu/types")
  target_compile_features(hako_sensor_device_gz PRIVATE cxx_std_17)
  target_compile_definitions(hako_sensor_device_gz PRIVATE
    HAKO_SENSOR_DEVICE_INPROC HAKO_SENSOR_DEVICE_SENSOR_HOST HAKO_SENSOR_DEVICE_MOTOR_STATUS
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_compile_definitions(hako_sensor_device_gz PRIVATE
    HAKO_SENSOR_DEVICE_PHYSICS HAKO_SENSOR_DEVICE_WITH_REFERENCE)
  target_link_libraries(hako_sensor_device_gz PRIVATE hakoniwa-core::shakoc)
  if(HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR)
    target_sources(hako_sensor_device_gz PRIVATE
      "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_imu_adapter.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_gps_adapter.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_baro_adapter.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/projectairsim_mag_adapter.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/src/airsim_implementation.cpp")
    target_include_directories(hako_sensor_device_gz PRIVATE
      "${HAKONIWA_SENSOR_ADAPTER_AIRSIM_DIR}/include" ${Boost_INCLUDE_DIRS})
    target_compile_definitions(hako_sensor_device_gz PRIVATE HAKO_SENSOR_DEVICE_WITH_AIRSIM)
  endif()
  # "gazebo": Gazebo's own sensor models (gz-sensors) as adapters of the sensor instances.
  set(HAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR "" CACHE PATH
      "hakoniwa-sensor-adapter-gazebo source tree: the \"gazebo\" adapters (empty: not built in)")
  if(HAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR)
    find_package(gz-sensors REQUIRED COMPONENTS imu magnetometer air_pressure navsat force_torque cpu_lidar)
    find_package(gz-transport REQUIRED)
    find_package(gz-msgs REQUIRED)
    find_package(sdformat REQUIRED)
    foreach(name gz_imu_sensor_adapter gz_mag_sensor_adapter gz_baro_sensor_adapter gz_gps_sensor_adapter
                 gz_force_torque_sensor_adapter gz_joint_sensor_adapter gz_lidar_sensor_adapter gz_ray_cast_world
                 gazebo_implementation)
      target_sources(hako_sensor_device_gz PRIVATE "${HAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR}/src/${name}.cpp")
    endforeach()
    target_include_directories(hako_sensor_device_gz PRIVATE "${HAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR}/include")
    target_compile_definitions(hako_sensor_device_gz PRIVATE
      "HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST=HAKO_SENSOR_DEVICE_IMPLEMENTATION(gazebo)"
      # its LiDAR, and its rays into the world that the physics hands over
      "HAKO_SENSOR_DEVICE_RAYS_LIST=HAKO_SENSOR_DEVICE_RAYS(gazebo)" HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR)
    target_link_libraries(hako_sensor_device_gz PRIVATE
      gz-sensors::imu gz-sensors::magnetometer gz-sensors::air_pressure gz-sensors::navsat gz-sensors::force_torque
      gz-sensors::cpu_lidar gz-transport::gz-transport gz-msgs::gz-msgs sdformat::sdformat)
  endif()
  target_link_libraries(hako_sensor_device_gz PRIVATE gz-sim::gz-sim ${CMAKE_DL_LIBS})
  configure_hako_dual_abi_target(hako_sensor_device_gz)
  set_target_properties(hako_sensor_device_gz PROPERTIES
    C_VISIBILITY_PRESET hidden CXX_VISIBILITY_PRESET hidden)
  # Load the plugin as Athrill does (board/gazebo/README.md, "Test the device").
  if(NOT WIN32)
    foreach(test hako_sensor_gz_machine_test hako_sensor_gz_lidar_test)
      add_executable(${test} ../gazebo/test/${test}.cpp)
      target_include_directories(${test} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../../include")
      target_compile_definitions(${test} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
      target_compile_features(${test} PRIVATE cxx_std_17)
      target_link_libraries(${test} PRIVATE ${CMAKE_DL_LIBS})
    endforeach()
  endif()
endif()
