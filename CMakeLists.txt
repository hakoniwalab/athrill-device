cmake_minimum_required(VERSION 3.16)
project(athrill-device VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
include(CTest)
include(GNUInstallDirs)

# Built with AddressSanitizer on macOS, a plugin that is loaded, closed and loaded again is reported as a
# variable defined twice (odr-violation), though it is one variable. With an indicator per variable it is not.
if(APPLE AND CMAKE_C_COMPILER_ID MATCHES "Clang" AND CMAKE_C_FLAGS MATCHES "-fsanitize=[a-z,-]*address")
  add_compile_options(-fsanitize-address-use-odr-indicator)
endif()
set(HAKO_ROBOT_RUNTIME_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../hakoniwa-robot-runtime/include"
  CACHE PATH "Robot Runtime headers")

add_library(athrill_device STATIC
  src/channel.c
  src/protocol_dma.c
  src/protocol_i2c.c
  src/protocol_sd.c
  src/protocol_spi.c
  src/protocol_uart.c
  src/bus_ports.c
  src/athrill_device.c
  src/aintc.c
  src/esp32c3_intmtx.c
  src/esp32s3_intmtx.c
  src/esp32s3_core1.c
  src/models/am1808_timer.c
  src/models/am1808_uart.c
  src/models/bcm7271_uart.c
  src/models/uart_16550.c
  src/models/am1808_gpio.c
  src/models/am1808_control.c
  src/models/am1808_pwm.c
  src/models/am1808_ehrpwm.c
  src/models/am1808_ecap.c
  src/models/am1808_edma.c
  src/models/am1808_spi.c
  src/models/am1808_mmc.c
  src/models/pru_core.c
  src/models/pru_decode.c
  src/models/am1808_pruss.c
  src/models/am1808_mcasp.c
  src/models/st7586s.c
  src/models/adis16470.c
  src/models/battery_source.c
  src/models/bmi055.c
  src/models/bmm150.c
  src/models/chip_rates.c
  src/models/fm25v02.c
  src/models/eeprom_24lc64.c
  src/models/ina228.c
  src/models/icm20689.c
  src/models/icm42688p.c
  src/models/icm45686.c
  src/models/icp201xx.c
  src/models/imu_filter.c
  src/models/ist8310.c
  src/models/mount_rotation.c
  src/models/ms5611.c
  src/models/bosch_bmp388.c
  src/models/bosch_bmi088_accel.c
  src/models/bosch_bmi088_gyro.c
  src/models/pwm_actuator.c
  src/models/pwm_beeper.c
  src/models/pwm_beeper_speaker.c
  src/bindings.c
  src/bindings_v1.c
  src/models/stm32_adc.c
  src/models/stm32_gpio.c
  src/models/stm32_exti.c
  src/models/stm32_dmamux.c
  src/models/stm32_dma.c
  src/models/stm32_sdmmc.c
  src/models/stm32h7_sdmmc.c
  src/models/disk_changes.c
  src/models/input_list.c
  src/models/sdcard.c
  src/models/sdcard_card.c
  src/models/register_block.c
  src/models/riscv_mtimer.c
  src/models/wdt_timer.c
  src/models/stm32_iwdg.c
  src/models/stm32_bxcan.c
  src/models/stm32_bxcan_filter.c
  src/models/stm32_fdcan.c
  src/models/stm32_fdcan_filter.c
  src/models/pl011_uart.c
  src/models/nxp_lpuart.c
  src/models/nxp_imx_gpio.c
  src/models/nxp_imx_gpt.c
  src/models/nxp_imx_edma.c
  src/models/nxp_flexio.c
  src/models/nxp_flexcan.c
  src/models/nxp_imx_adc.c
  src/models/nxp_lpi2c.c
  src/models/nxp_lpspi.c
  src/models/nxp_usdhc.c
  src/models/nxp_imx_qtimer.c
  src/models/bcm2835_aux.c
  src/models/esp32c3_uart.c
  src/models/esp32c3_flash.c
  src/models/esp32c3_sha.c
  src/models/esp32c3_systimer.c
  src/models/esp32c3_rtc_cntl.c
  src/models/esp32c3_system.c
  src/models/esp32c3_timg.c
  src/models/esp32_gpio.c
  src/models/esp32_spi.c
  src/models/esp32_gdma.c
  src/models/esp32_adc.c
  src/models/esp32_ledc.c
  src/models/esp32_i2c.c
  src/models/esp32_wifi.c
  src/models/spi_nor.c
  src/models/esp32_vhci.c
  src/models/bt_radio.c
  src/models/bcm_bt.c
  src/models/bcm_bt_patch.c
  src/models/h4.c
  src/models/hci.c
  src/models/hci_le.c
  src/models/le_link.c src/models/le_connection.c
  src/models/ethernet_link.c
  src/models/virtio_mmio.c
  src/models/virtio_block.c
  src/models/virtio_net.c
  src/models/cadence_gem.c
  src/models/ethernet_phy.c
  src/models/bcm2835_gpio.c
  src/models/brcmstb_gpio.c
  src/models/brcmstb_reset.c
  src/models/bcm2712_mip.c
  src/models/bcm2712_pcie.c
  src/models/pci_config.c
  src/models/rp1.c
  src/models/rp1_bus.c
  src/models/rp1_gpio.c
  src/models/rp1_pwm.c
  src/models/mark_space.c
  src/models/bcm2835_spi.c
  src/models/bcm2835_i2c.c
  src/models/dw_i2c.c
  src/models/dw_ssi.c
  src/models/dw_axi_dmac.c
  src/models/bcm2835_pwm.c
  src/models/bcm2835_mailbox.c
  src/models/screen_input.c
  src/models/screen_vnc.c
  src/models/bcm2835_dma.c
  src/models/bcm2835_sdhost.c
  src/models/bcm2835_sdhci.c
  src/models/bcm2711_emmc2.c
  src/models/sdio_card.c
  src/models/brcm_backplane.c
  src/models/brcm_boot.c
  src/models/sdpcm.c
  src/models/bcdc.c
  src/models/brcm_fmac.c
  src/models/brcm_events.c
  src/models/brcm_data.c
  src/models/virtual_ap.c
  src/models/wifi_ap.c
  src/models/echo_host.c
  src/models/bcm2835_pm.c
  src/models/bcm2835_usb.c
  src/models/xhci.c
  src/models/dwc3.c
  src/models/usb_acm.c
  src/models/usb_input.c
  src/can_frame.c
  src/models/mcp2515.c
  src/models/w5500.c
  src/models/raspimouse_pulse_counter.c
  src/models/mcp3204.c
  src/models/ads7957.c
  src/models/ev3_config.c
  src/models/ev3_ports.c
  src/models/ev3_uart_sensor.c
  src/models/raspimouse_light_sensors.c
  src/models/shakti_uart.c
  src/models/shakti_uart_tcp.c
  src/models/bench_sensor.c
  src/models/esc_fault_bypass.c
  src/models/gpio_high.c
  src/models/gpio_keys.c
  src/models/dshot_esc.c
  src/models/esc_fault_schedule.c
  src/models/stm32_i2c.c
  src/models/stm32_spi.c
  src/models/stm32_spi_bindings.c
  src/models/spi_bus.c
  src/models/stm32h7_spi.c
  src/models/stm32_uart.c
  src/models/stm32_uart_link.c
  src/models/stm32_uart_tcp.c
  src/models/stm32_uart_udp.c
  src/models/stm32_tim.c
  src/models/ublox_m8.c
  src/models/crsf_receiver.c
  src/models/mavlink_scenario.c
  src/models/scenario.c
  src/sha256.c
  third_party/libfdt/libfdt.c)
add_library(athrill-device::athrill-device ALIAS athrill_device)
if(WIN32)
  target_sources(athrill_device PRIVATE src/net/net_windows.c)
else()
  target_sources(athrill_device PRIVATE src/net/net_posix.c)
endif()
target_include_directories(athrill_device PRIVATE src/net)

# Experiment, off by default: the runtime skips the ticks of models that
# report a tick contract (docs/design/tick-skip.md), when the target also
# passes the host value DEVICE_CONFIG_DEVICE_TICK_SKIP 1.
option(ATHRILL_DEVICE_ENABLE_TICK_SKIP "Skip the ticks of models that report a tick contract (experiment)" OFF)
if(ATHRILL_DEVICE_ENABLE_TICK_SKIP)
  target_compile_definitions(athrill_device PRIVATE ATHRILL_DEVICE_TICK_SKIP)
endif()
target_include_directories(athrill_device
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE src third_party/libfdt)
# Values the SVD does not hold (#32 rule 3), one header per model in
# targets/stm32/config; replace them with your own headers through
# ATHRILL_STM32_CONFIG_DIR (searched first).
set(ATHRILL_STM32_CONFIG_DIR "" CACHE PATH "Directory with user model configuration headers (stm32_*_config.h)")
if(ATHRILL_STM32_CONFIG_DIR)
  get_filename_component(_athrill_stm32_config "${ATHRILL_STM32_CONFIG_DIR}" ABSOLUTE)
  target_include_directories(athrill_device PRIVATE "${_athrill_stm32_config}")
endif()
target_include_directories(athrill_device PRIVATE targets/stm32/config)
# Bindings (spec/bindings/*_gen.yaml) are read at start-up with libyaml: the
# host's, found with pkg-config, or built here from a checkout of its sources.
set(ATHRILL_DEVICE_YAML_SOURCE_DIR "" CACHE PATH "Checkout of libyaml to build and link statically (empty: the host's libyaml)")
# A release links libyaml statically, so its athrill3 runs without libyaml installed.
option(ATHRILL_DEVICE_STATIC_YAML "Link libyaml statically" OFF)
if(ATHRILL_DEVICE_YAML_SOURCE_DIR)
  include(cmake/libyaml.cmake)
  set(ATHRILL_DEVICE_YAML athrill_device_yaml)
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(YAML REQUIRED IMPORTED_TARGET yaml-0.1)
  set(ATHRILL_DEVICE_YAML PkgConfig::YAML)
  if(ATHRILL_DEVICE_STATIC_YAML)
    find_library(ATHRILL_DEVICE_YAML_STATIC NAMES libyaml.a HINTS ${YAML_LIBRARY_DIRS} REQUIRED)
    set(ATHRILL_DEVICE_YAML ${ATHRILL_DEVICE_YAML_STATIC})
  endif()
endif()
set(ATHRILL_DEVICE_BINDINGS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/spec/bindings" CACHE PATH
  "Default directory of the generated bindings (override at run time with ATHRILL_DEVICE_BINDINGS_DIR)")
target_compile_definitions(athrill_device PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
  ATHRILL_DEVICE_BINDINGS_DEFAULT_DIR="${ATHRILL_DEVICE_BINDINGS_DIR}")
find_package(Threads REQUIRED)
# libm is part of the C runtime on Windows.
set(ATHRILL_DEVICE_LIBM "")
if(UNIX)
  set(ATHRILL_DEVICE_LIBM m)
endif()
target_include_directories(athrill_device PRIVATE ${YAML_INCLUDE_DIRS})
target_link_libraries(athrill_device PUBLIC ${CMAKE_DL_LIBS} ${ATHRILL_DEVICE_LIBM} ${ATHRILL_DEVICE_YAML} Threads::Threads)
if(APPLE)
  target_link_libraries(athrill_device PUBLIC "-framework AudioToolbox")
endif()
# Native Windows (MSVC, Zig): dlfcn.h, dirent.h, and pthread.h map onto Win32 from
# compat/windows, and unistd.h comes from Athrill core's compat headers.
if(WIN32)
  set(ATHRILL_DEVICE_WINDOWS_COMPAT_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/compat/windows")
  if(DEFINED ATHRILL_WINDOWS_COMPAT_INCLUDE_DIR)
    list(APPEND ATHRILL_DEVICE_WINDOWS_COMPAT_DIRS "${ATHRILL_WINDOWS_COMPAT_INCLUDE_DIR}")
  endif()
  target_include_directories(athrill_device BEFORE PRIVATE ${ATHRILL_DEVICE_WINDOWS_COMPAT_DIRS})
  target_link_libraries(athrill_device PUBLIC ws2_32)
  # A static libyaml (vcpkg x64-windows-static) needs YAML_DECLARE_STATIC, or
  # yaml.h declares its functions __declspec(dllimport).
  if(ATHRILL_DEVICE_STATIC_YAML OR VCPKG_TARGET_TRIPLET MATCHES "-static")
    target_compile_definitions(athrill_device PUBLIC YAML_DECLARE_STATIC)
  endif()
  if(MSVC)
    # <stdatomic.h> (the UART TCP rings) needs this switch on MSVC 17.5 and later.
    target_compile_options(athrill_device PRIVATE /experimental:c11atomics)
  endif()
endif()

# Dependency-free reference plugin used by board/boot checks.  Production
# Hakoniwa and in-process variants are built from board/common and use the
# same model implementation with their respective link backends.
add_library(athrill_hakoniwa_sensor MODULE
  board/common/src/hako_sensor_device_model.c
  board/common/src/hako_sensor_history.c
  board/common/src/hako_sensor_registers_model.c
  board/common/src/hako_sensor_instance_model.c
  board/common/src/hako_sensor_device.c)
target_include_directories(athrill_hakoniwa_sensor PRIVATE
  include board/common/src board/common/include)
target_compile_definitions(athrill_hakoniwa_sensor PRIVATE
  ATHRILL_DEVICE_STANDALONE_TYPES ATHRILL_HAKONIWA_PASSIVE)
target_link_libraries(athrill_hakoniwa_sensor PRIVATE Threads::Threads)
set_target_properties(athrill_hakoniwa_sensor PROPERTIES
  PREFIX "" OUTPUT_NAME "athrill_hakoniwa_sensor")

set(robot_link_sources
  board/robot-runtime/src/hako_sensor_device_link_robot_runtime.c
  board/common/src/hako_sensor_physics_module.c src/models/input_list.c)
set(ev3_sources board/ev3/src/ev3_body.c board/ev3/src/ev3_motors.c
  src/models/ev3_config.c board/ev3/src/ev3_runtime.c board/common/src/hako_step_worker.c)
set(robot_state_sources board/common/src/hako_runtime_state.c board/common/src/hako_sensor_physics_state.c)
set(robot_includes include board/common/src board/common/include board/robot-runtime/src src/models)

option(ATHRILL_DEVICE_WITH_ROBOT_RUNTIME "Build the plugins that use the Hakoniwa Robot Runtime" OFF)
if(ATHRILL_DEVICE_WITH_ROBOT_RUNTIME)
  enable_language(CXX)
  find_package(hakoniwa_robot_runtime CONFIG REQUIRED)
  find_package(hakoniwa_robot_runtime_link CONFIG QUIET)
  if(TARGET hakoniwa::robot_runtime_link)
    set(robot_outputs hakoniwa::robot_runtime_link)
  elseif(TARGET hakoniwa_robot_runtime_link)
    set(robot_outputs hakoniwa_robot_runtime_link)
  endif()
  add_library(athrill_raspimouse MODULE ${robot_link_sources}
    board/raspimouse/src/raspimouse_body.c board/raspimouse/src/raspimouse_world.c)
  add_library(athrill_ev3 MODULE ${robot_link_sources} ${ev3_sources})
  # A Runtime that can be saved gives snapshots of the robot
  get_target_property(robot_runtime_includes hakoniwa::robot_runtime INTERFACE_INCLUDE_DIRECTORIES)
  set(CMAKE_REQUIRED_INCLUDES ${robot_runtime_includes})
  include(CheckIncludeFile)
  check_include_file(hakoniwa/robot_runtime/embedded/state.h HAKO_ROBOT_RUNTIME_HAS_STATE)
  unset(CMAKE_REQUIRED_INCLUDES)
  if(HAKO_ROBOT_RUNTIME_HAS_STATE)
    target_sources(athrill_ev3 PRIVATE ${robot_state_sources})
    target_compile_definitions(athrill_ev3 PRIVATE HAKO_SENSOR_DEVICE_SNAPSHOT)
  endif()
  foreach(target IN ITEMS athrill_raspimouse athrill_ev3)
    target_include_directories(${target} PRIVATE ${robot_includes} board/ev3/src board/raspimouse/src)
    target_compile_definitions(${target} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_link_libraries(${target} PRIVATE hakoniwa::robot_runtime Threads::Threads
      ${CMAKE_DL_LIBS} ${ATHRILL_DEVICE_LIBM})
    if(robot_outputs)
      target_compile_definitions(${target} PRIVATE HAKO_ROBOT_RUNTIME_LINK)
      target_link_libraries(${target} PRIVATE ${robot_outputs})
    endif()
    set_target_properties(${target} PROPERTIES PREFIX "" C_VISIBILITY_PRESET hidden LINKER_LANGUAGE CXX)
  endforeach()
endif()

# The bus between the machines of one athrill3 (docs/device-bus.md), a module that athrill3 loads. A target that builds
# this repository as a part of its own does not need it.
set(_athrill_device_bus_default OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_athrill_device_bus_default ON)
endif()
option(ATHRILL_DEVICE_BUILD_BUS "Build athrill-device-bus" ${_athrill_device_bus_default})
if(ATHRILL_DEVICE_BUILD_BUS)
  enable_language(CXX)
  add_library(athrill_device_bus MODULE src/bus/bus_config.cpp src/bus/device_bus.cpp src/can_frame.c)
  target_compile_features(athrill_device_bus PRIVATE cxx_std_17)
  target_include_directories(athrill_device_bus PRIVATE include)
  target_include_directories(athrill_device_bus PRIVATE ${YAML_INCLUDE_DIRS})
  target_link_libraries(athrill_device_bus PRIVATE ${ATHRILL_DEVICE_YAML} Threads::Threads)
  set_target_properties(athrill_device_bus PROPERTIES
    PREFIX "" OUTPUT_NAME "athrill_device_bus" CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
endif()

if(BUILD_TESTING)
  enable_language(CXX)
  add_executable(test_hako_aircraft_round tests/test_hako_aircraft_round.cpp)
  target_compile_features(test_hako_aircraft_round PRIVATE cxx_std_17)
  target_include_directories(test_hako_aircraft_round PRIVATE board/common/src)
  target_link_libraries(test_hako_aircraft_round PRIVATE Threads::Threads)
  add_test(NAME hako-aircraft-round COMMAND test_hako_aircraft_round)
  set_tests_properties(hako-aircraft-round PROPERTIES TIMEOUT 60)
  if(ATHRILL_DEVICE_BUILD_BUS)
    add_executable(test_device_bus tests/test_device_bus.cpp)
    target_compile_features(test_device_bus PRIVATE cxx_std_17)
    target_include_directories(test_device_bus PRIVATE include)
    if(WIN32)
      target_include_directories(test_device_bus BEFORE PRIVATE compat/windows)
    endif()
    target_link_libraries(test_device_bus PRIVATE ${CMAKE_DL_LIBS} Threads::Threads)
    add_dependencies(test_device_bus athrill_device_bus)
    # The numbers are those of the rules in docs/device-bus.md.
    foreach(_case IN ITEMS DB-03 DB-04 DB-10 DB-13 DB-14 DB-16 DB-21 DB-22 DB-24 DB-25 DB-27 DB-28 DB-29
        DB-30 DB-30-threads DB-41 DB-42 DB-43 DB-44 DB-45 DB-46 DB-47 DB-48 DB-49 DB-50 DB-51 can-life can-immediate can-random
        DB-24-ethernet DB-17-ethernet cycle ports config)
      add_test(NAME device-bus-${_case} COMMAND test_device_bus $<TARGET_FILE:athrill_device_bus> ${_case})
      set_tests_properties(device-bus-${_case} PROPERTIES TIMEOUT 60)
    endforeach()
    add_executable(test_device_bus_uart tests/test_device_bus_uart.cpp)
    target_compile_features(test_device_bus_uart PRIVATE cxx_std_17)
    target_compile_definitions(test_device_bus_uart PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    if(WIN32)
      target_include_directories(test_device_bus_uart BEFORE PRIVATE compat/windows)
    endif()
    target_link_libraries(test_device_bus_uart PRIVATE athrill_device ${CMAKE_DL_LIBS})
    add_dependencies(test_device_bus_uart athrill_device_bus)
    foreach(_case IN ITEMS one stream settings receiver overrun overrun-interrupt
        fifo console reset end without-time alone refused child-above-4g)
      add_test(NAME device-bus-uart-${_case}
        COMMAND test_device_bus_uart $<TARGET_FILE:athrill_device_bus> ${_case})
      # Every frame has to be told before the boundary (DB-27), and every rule of the bus holds for the models too.
      set_tests_properties(device-bus-uart-${_case} PROPERTIES TIMEOUT 60 FAIL_REGULAR_EXPRESSION "told late [1-9]")
    endforeach()
    foreach(_model IN ITEMS bxcan fdcan)
      add_executable(test_stm32_${_model}_bus tests/test_stm32_${_model}_bus.cpp)
      target_compile_features(test_stm32_${_model}_bus PRIVATE cxx_std_17)
      target_compile_definitions(test_stm32_${_model}_bus PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
      target_include_directories(test_stm32_${_model}_bus PRIVATE src)
      if(WIN32)
        target_include_directories(test_stm32_${_model}_bus BEFORE PRIVATE compat/windows)
      endif()
      target_link_libraries(test_stm32_${_model}_bus PRIVATE athrill_device ${CMAKE_DL_LIBS})
      add_dependencies(test_stm32_${_model}_bus athrill_device_bus)
    endforeach()
    foreach(_test IN ITEMS bxcan:two bxcan:same-machine bxcan:late bxcan:mcp2515 bxcan:repeat
                           fdcan:two fdcan:same-machine fdcan:bxcan fdcan:mcp2515 fdcan:repeat)
      string(REPLACE ":" ";" _parts ${_test})
      list(GET _parts 0 _model)
      list(GET _parts 1 _case)
      add_test(NAME stm32-${_model}-bus-${_case}
        COMMAND test_stm32_${_model}_bus $<TARGET_FILE:athrill_device_bus> ${_case})
      set_tests_properties(stm32-${_model}-bus-${_case} PROPERTIES TIMEOUT 60
        FAIL_REGULAR_EXPRESSION "told late [1-9]")
    endforeach()
    add_executable(test_nxp_flexcan_bus tests/test_nxp_flexcan_bus.cpp)
    target_compile_features(test_nxp_flexcan_bus PRIVATE cxx_std_17)
    target_compile_definitions(test_nxp_flexcan_bus PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_nxp_flexcan_bus PRIVATE src)
    if(WIN32)
      target_include_directories(test_nxp_flexcan_bus BEFORE PRIVATE compat/windows)
    endif()
    target_link_libraries(test_nxp_flexcan_bus PRIVATE athrill_device ${CMAKE_DL_LIBS})
    add_dependencies(test_nxp_flexcan_bus athrill_device_bus)
    foreach(_case IN ITEMS two fd late bxcan repeat)
      add_test(NAME nxp-flexcan-bus-${_case}
        COMMAND test_nxp_flexcan_bus $<TARGET_FILE:athrill_device_bus> ${_case})
      set_tests_properties(nxp-flexcan-bus-${_case} PROPERTIES TIMEOUT 60 FAIL_REGULAR_EXPRESSION "told late [1-9]")
    endforeach()
    foreach(_case IN ITEMS ethernet ethernet-loss ethernet-alone)
      add_test(NAME device-bus-${_case} COMMAND test_device_bus_uart $<TARGET_FILE:athrill_device_bus> ${_case})
      set_tests_properties(device-bus-${_case} PROPERTIES TIMEOUT 60 FAIL_REGULAR_EXPRESSION "told late [1-9]")
    endforeach()
    add_executable(test_mcp2515_bus tests/test_mcp2515_bus.cpp)
    target_compile_features(test_mcp2515_bus PRIVATE cxx_std_17)
    target_compile_definitions(test_mcp2515_bus PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_mcp2515_bus PRIVATE src src/models)
    if(WIN32)
      target_include_directories(test_mcp2515_bus BEFORE PRIVATE compat/windows)
    endif()
    target_link_libraries(test_mcp2515_bus PRIVATE athrill_device ${CMAKE_DL_LIBS})
    add_dependencies(test_mcp2515_bus athrill_device_bus)
    add_executable(test_bcm_bt_bus tests/test_bcm_bt_bus.cpp)
    target_compile_features(test_bcm_bt_bus PRIVATE cxx_std_17)
    target_compile_definitions(test_bcm_bt_bus PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_bcm_bt_bus PRIVATE src src/models)
    if(WIN32)
      target_include_directories(test_bcm_bt_bus BEFORE PRIVATE compat/windows)
    endif()
    target_link_libraries(test_bcm_bt_bus PRIVATE athrill_device ${CMAKE_DL_LIBS} Threads::Threads)
    add_dependencies(test_bcm_bt_bus athrill_device_bus)
    foreach(_case IN ITEMS find every-event cycles repeat power connect connect-again connection-power
        connection-repeat)
      add_test(NAME bcm-bt-bus-${_case} COMMAND test_bcm_bt_bus $<TARGET_FILE:athrill_device_bus> ${_case})
      set_tests_properties(bcm-bt-bus-${_case} PROPERTIES TIMEOUT 60 FAIL_REGULAR_EXPRESSION "told late [1-9]")
    endforeach()
    add_test(NAME esp32-vhci-bus COMMAND test_bcm_bt_bus $<TARGET_FILE:athrill_device_bus> vhci)
    set_tests_properties(esp32-vhci-bus PROPERTIES TIMEOUT 60 FAIL_REGULAR_EXPRESSION "told late [1-9]")
    add_test(NAME device-bus-mcp2515
      COMMAND test_mcp2515_bus $<TARGET_FILE:athrill_device_bus> mcp2515-bus.json)
    set_tests_properties(device-bus-mcp2515 PROPERTIES TIMEOUT 60)
    set_tests_properties(device-bus-DB-17-ethernet PROPERTIES
      PASS_REGULAR_EXPRESSION "other not receiving 1, .*too short 1")
    set_tests_properties(device-bus-DB-50 PROPERTIES PASS_REGULAR_EXPRESSION "nobody there 1, other not receiving 0, .*lost by a cut 2")
    set_tests_properties(device-bus-config PROPERTIES PASS_REGULAR_EXPRESSION "lost by a cut 0" FAIL_REGULAR_EXPRESSION "check failed")
    set_tests_properties(device-bus-ethernet-loss PROPERTIES
      PASS_REGULAR_EXPRESSION "WARNING: .*lost a frame.*lost 3 frames on the bus"
      FAIL_REGULAR_EXPRESSION "told late [1-9];WARNING: .*lost a frame.*WARNING: .*lost a frame")
  endif()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  # It reads the sources of all boards, also of those that are not built for Windows. The result is the same everywhere.
  if(NOT WIN32)
    add_test(NAME state-fields
      COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tools/state_fields.py")
    set_tests_properties(state-fields PROPERTIES SKIP_RETURN_CODE 77)
  endif()
  add_test(NAME state-fields-tests
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_state_fields.py")
  set_tests_properties(state-fields-tests PROPERTIES SKIP_RETURN_CODE 77)
  # Each built-in model can be saved and has a specification with a test, or is in docs/spec/state-missing.txt.
  add_test(NAME state-coverage
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tools/state_coverage.py" --ctest "${CMAKE_CTEST_COMMAND}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
  add_test(NAME state-coverage-tests
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_state_coverage.py")
  # The state specifications, docs/design/state. One tool, a table for each part.
  # The sources of each part's model, for the test with broken values. It needs the sanitizers in the model too.
  set(state_model_uart_16550 am1808_uart uart_16550)
  set(state_model_bcm7271_uart bcm7271_uart uart_16550)
  set(state_model_sd_card sdcard sdcard_card disk_changes)
  set(state_model_am1808_timer am1808_timer)
  set(state_model_ads7957 ads7957 spi_bus)
  set(state_model_am1808_edma am1808_edma)
  set(state_model_am1808_mmc am1808_mmc)
  set(state_model_am1808_ehrpwm am1808_ehrpwm am1808_pwm)
  set(state_model_am1808_ecap am1808_ecap am1808_pwm)
  set(state_model_aintc ../aintc)
  set(state_model_esp32c3_intmtx ../esp32c3_intmtx)
  set(state_model_esp32s3_intmtx ../esp32s3_intmtx)
  set(state_model_esp32s3_core1 ../esp32s3_core1)
  set(state_model_channel) # the broken test has it anyway
  set(state_model_st7586s st7586s screen_input spi_bus)
  set(state_model_spi_bus spi_bus)
  set(state_model_am1808_spi am1808_spi spi_bus)
  set(state_model_am1808_pruss am1808_pruss pru_core pru_decode)
  set(state_model_am1808_gpio am1808_gpio)
  set(state_model_gpio_keys gpio_keys input_list)
  set(state_model_am1808_control am1808_control)
  set(state_model_register_block register_block)
  set(state_model_pwm_beeper pwm_beeper)
  set(state_model_am1808_mcasp am1808_mcasp)
  set(state_model_ev3_ports ev3_ports ev3_config)
  set(state_model_ev3_uart_sensor ev3_uart_sensor)
  set(state_model_stm32_iwdg stm32_iwdg)
  set(state_model_bcm2835_pm bcm2835_pm)
  set(state_model_bcm2835_pwm bcm2835_pwm mark_space)
  set(state_model_w5500 w5500)
  set(state_model_bcm2835_usb bcm2835_usb usb_input)
  set(state_model_usb_acm usb_acm)
  set(state_model_xhci xhci dwc3 usb_input)
  set(state_model_bcm2835_sdhci bcm2835_sdhci ../protocol_sd)
  set(state_model_bcm2711_emmc2 bcm2711_emmc2 ../protocol_sd)
  set(state_model_mcp3204 mcp3204)
  set(state_model_raspimouse_light_sensors raspimouse_light_sensors)
  set(state_model_raspimouse_pulse_counter raspimouse_pulse_counter)
  set(state_model_sdio_card sdio_card brcm_backplane brcm_boot brcm_data brcm_events brcm_fmac sdpcm bcdc virtual_ap)
  set(bt_controller bt_radio h4 hci hci_le le_link le_connection)
  set(state_model_bcm_bt bcm_bt bcm_bt_patch ${bt_controller})
  set(state_model_esp32_vhci esp32_vhci ${bt_controller})
  set(state_model_virtio_net virtio_net virtio_mmio)
  set(state_model_cadence_gem cadence_gem ethernet_phy)
  set(state_model_virtio_block virtio_block virtio_mmio)
  set(state_model_mcp2515 mcp2515 ../can_frame)
  set(state_model_bcm2835_aux bcm2835_aux)
  set(state_model_esp32c3_uart esp32c3_uart)
  set(state_model_esp32c3_flash esp32c3_flash spi_nor)
  set(state_model_esp32c3_sha esp32c3_sha ../sha256)
  set(state_model_esp32c3_systimer esp32c3_systimer)
  set(state_model_esp32c3_rtc_cntl esp32c3_rtc_cntl)
  set(state_model_esp32c3_system esp32c3_system)
  set(state_model_esp32c3_timg esp32c3_timg)
  set(state_model_esp32_gpio esp32_gpio)
  set(state_model_esp32_spi esp32_spi spi_bus)
  set(state_model_esp32_gdma esp32_gdma)
  set(state_model_esp32_adc esp32_adc)
  set(state_model_esp32_ledc esp32_ledc)
  set(state_model_esp32_i2c esp32_i2c)
  set(state_model_esp32_wifi esp32_wifi wifi_ap virtual_ap echo_host)
  set(state_model_echo_host echo_host)
  set(state_model_esp32s3_uart esp32c3_uart)
  set(state_model_esp32s3_systimer esp32c3_systimer)
  set(state_model_esp32s3_timg esp32c3_timg)
  set(state_model_esp32s3_flash esp32c3_flash spi_nor)
  set(state_model_esp32s3_sha esp32c3_sha ../sha256)
  set(state_model_esp32s3_rtc_cntl esp32c3_rtc_cntl)
  set(state_model_esp32s3_system esp32c3_system)
  set(state_model_bcm2835_spi bcm2835_spi spi_bus)
  set(state_model_bcm2835_i2c bcm2835_i2c)
  set(state_model_dw_i2c dw_i2c)
  set(state_model_dw_ssi dw_ssi spi_bus)
  set(state_model_dw_axi_dmac dw_axi_dmac)
  set(state_model_bcm2835_gpio bcm2835_gpio)
  set(state_model_brcmstb_gpio brcmstb_gpio)
  set(state_model_rp1_gpio rp1_gpio)
  set(state_model_rp1_pwm rp1_pwm mark_space)
  set(state_model_brcmstb_rescal brcmstb_reset)
  set(state_model_brcmstb_reset brcmstb_reset)
  set(state_model_bcm2712_mip bcm2712_mip)
  set(state_model_bcm2835_dma bcm2835_dma ../protocol_dma)
  set(state_model_bcm2835_sdhost bcm2835_sdhost ../protocol_sd)
  set(state_model_bcm2835_mailbox bcm2835_mailbox screen_input)
  set(state_model_pl011_uart) # the test includes it
  set(state_link_bcm2835_mailbox athrill_device) # for the screen, which no test opens
  set(state_model_stm32_gpio stm32_gpio)
  set(state_model_stm32_exti) # these two tests include it
  set(state_model_stm32_syscfg)
  set(state_model_stm32_adc battery_source) # and this one its model
  set(state_model_stm32_i2c stm32_i2c ../protocol_i2c)
  set(state_model_stm32_spi stm32_spi stm32_spi_bindings spi_bus)
  set(state_model_stm32_dma stm32_dma ../protocol_dma)
  set(state_model_stm32_dmamux stm32_dmamux)
  set(state_link_stm32_dmamux athrill_device) # for the bindings
  set(state_model_stm32_fdcan stm32_fdcan stm32_fdcan_filter ../can_frame)
  set(state_link_stm32_fdcan athrill_device) # for the clock rates
  set(state_model_ist8310 ist8310 mount_rotation)
  set(state_model_ms5611 ms5611)
  set(state_model_ina228 ina228 battery_source)
  set(state_model_fm25v02 fm25v02)
  set(state_model_eeprom_24lc64 eeprom_24lc64)
  set(state_model_bench_sensor bench_sensor)
  set(state_model_pwm_actuator pwm_actuator)
  set(state_model_ublox_m8 ublox_m8)
  set(state_model_dshot_esc dshot_esc)
  set(state_model_imu_filter imu_filter)
  set(state_model_icm20689 icm20689 imu_filter chip_rates mount_rotation)
  set(state_model_icm42688p icm42688p imu_filter chip_rates mount_rotation)
  set(state_model_icm45686 icm45686 imu_filter chip_rates mount_rotation)
  set(state_model_bmi055 bmi055 imu_filter chip_rates mount_rotation)
  set(state_model_stm32_sdmmc stm32_sdmmc stm32h7_sdmmc ../protocol_sd)
  set(state_model_stm32_tim stm32_tim)
  set(state_model_stm32_uart stm32_uart_link) # the test includes the model
  set(state_link_stm32_uart athrill_device) # for the clock rates
  set(state_model_stm32h7_spi stm32h7_spi stm32_spi_bindings spi_bus)
  set(state_link_stm32h7_spi athrill_device)
  set(state_link_stm32_spi athrill_device) # both for the bindings, which need no sanitizer
  if(NOT WIN32)
    include(CheckCSourceCompiles)
    set(state_sanitizers -fsanitize=address,undefined -fno-sanitize-recover=all)
    set(CMAKE_REQUIRED_FLAGS "-fsanitize=address,undefined -fno-sanitize-recover=all")
    check_c_source_compiles("int main(void) { return 0; }" ATHRILL_DEVICE_SANITIZERS)
    unset(CMAKE_REQUIRED_FLAGS)
  endif()
  foreach(part IN ITEMS uart_16550 bcm7271_uart sd_card am1808_timer ads7957 am1808_edma am1808_mmc am1808_ehrpwm am1808_ecap aintc
      channel st7586s spi_bus am1808_spi am1808_pruss
      am1808_gpio gpio_keys am1808_control register_block pwm_beeper am1808_mcasp ev3_ports ev3_uart_sensor
      stm32_iwdg stm32_gpio stm32_exti stm32_syscfg stm32_adc stm32_i2c stm32_spi stm32h7_spi stm32_tim stm32_uart stm32_dma
      stm32_dmamux stm32_sdmmc stm32_fdcan ist8310 ms5611 ina228 fm25v02 eeprom_24lc64
      bench_sensor pwm_actuator ublox_m8 dshot_esc imu_filter icm20689 icm42688p icm45686 bmi055
      bcm2835_pm bcm2835_gpio bcm2835_dma bcm2835_sdhost bcm2835_mailbox pl011_uart bcm2835_pwm bcm2835_i2c bcm2835_spi bcm2835_aux mcp2515 w5500 virtio_block virtio_net cadence_gem bcm2835_usb usb_acm xhci bcm2835_sdhci sdio_card bcm_bt bcm2711_emmc2
      mcp3204 raspimouse_light_sensors raspimouse_pulse_counter brcmstb_gpio esp32c3_uart brcmstb_rescal brcmstb_reset bcm2712_mip
      rp1_gpio esp32c3_flash esp32c3_sha esp32c3_systimer esp32c3_rtc_cntl esp32c3_system esp32c3_timg esp32c3_intmtx esp32_gpio esp32_spi esp32_gdma esp32_adc esp32_ledc esp32_i2c
      esp32s3_uart esp32s3_systimer esp32s3_timg esp32s3_flash esp32s3_sha esp32s3_rtc_cntl esp32s3_system esp32s3_intmtx esp32s3_core1
      rp1_pwm dw_i2c dw_ssi dw_axi_dmac esp32_wifi esp32_vhci echo_host)
    set(state_test tests/state/${part}.c)
    if(part STREQUAL "bcm7271_uart")
      set(state_test tests/state/uart_16550.c)
    endif()
    add_executable(test_state_${part} ${state_test} tests/state/part_check.c)
    target_compile_definitions(test_state_${part} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_state_${part} PRIVATE tests tests/state src/models src/net)
    target_link_libraries(test_state_${part} PRIVATE athrill_device)
    add_test(NAME state-spec-${part} COMMAND test_state_${part})
    if(ATHRILL_DEVICE_SANITIZERS)
      list(TRANSFORM state_model_${part} REPLACE "(.+)" "src/models/\\1.c" OUTPUT_VARIABLE sources)
      add_executable(test_state_${part}_broken ${state_test} tests/state/part_check.c ${sources}
        src/protocol_spi.c src/protocol_uart.c src/channel.c)
      target_compile_definitions(test_state_${part}_broken PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
      target_include_directories(test_state_${part}_broken PRIVATE include src src/models src/net tests tests/state
        targets/stm32/config)
      target_compile_options(test_state_${part}_broken PRIVATE -O1 ${state_sanitizers})
      target_link_options(test_state_${part}_broken PRIVATE ${state_sanitizers})
      target_link_libraries(test_state_${part}_broken PRIVATE ${state_link_${part}} ${ATHRILL_DEVICE_LIBM})
      add_test(NAME state-broken-${part} COMMAND "${Python3_EXECUTABLE}" -B
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/state/state_checks.py" $<TARGET_FILE:test_state_${part}_broken>)
      set_tests_properties(state-broken-${part} PROPERTIES SKIP_RETURN_CODE 77)
    endif()
  endforeach()
  foreach(model IN ITEMS nxp_imx_gpio am1808_gpio)
    add_executable(test_gpio_snapshot_${model} tests/gpio/gpio_snapshot.c)
    target_compile_definitions(test_gpio_snapshot_${model} PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES SNAPSHOT="gen/${model}_snapshot.h")
    target_link_libraries(test_gpio_snapshot_${model} PRIVATE athrill_device)
    if(TARGET test_state_${model})
      add_test(NAME state-spec-gpio-${model} COMMAND test_gpio_snapshot_${model})
    else()
      add_test(NAME state-spec-${model} COMMAND test_gpio_snapshot_${model})
    endif()
    add_executable(test_gpio_glue_${model} tests/gpio/gpio_glue.c)
    target_compile_definitions(test_gpio_glue_${model} PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES GLUE="gen/${model}_glue.h")
    target_link_libraries(test_gpio_glue_${model} PRIVATE athrill_device)
    add_test(NAME gpio-glue-${model} COMMAND test_gpio_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_imx_gpt)
    add_executable(test_timer_snapshot_${model} tests/timer/timer_snapshot.c)
    target_compile_definitions(test_timer_snapshot_${model} PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES SNAPSHOT="gen/${model}_snapshot.h")
    target_link_libraries(test_timer_snapshot_${model} PRIVATE athrill_device)
    add_test(NAME state-spec-${model} COMMAND test_timer_snapshot_${model})
    add_executable(test_timer_glue_${model} tests/timer/timer_glue.c)
    target_compile_definitions(test_timer_glue_${model} PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES GLUE="gen/${model}_glue.h")
    target_link_libraries(test_timer_glue_${model} PRIVATE athrill_device)
    add_test(NAME timer-glue-${model} COMMAND test_timer_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_imx_edma)
    foreach(suite IN ITEMS glue snapshot halt)
      add_executable(test_dma_${suite}_${model} tests/dma/dma_${suite}.c)
      target_compile_definitions(test_dma_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_dma_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_dma_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_dma_snapshot_${model})
    add_test(NAME dma-glue-${model} COMMAND test_dma_glue_${model})
    add_test(NAME dma-halt-${model} COMMAND test_dma_halt_${model})
  endforeach()
  foreach(model IN ITEMS nxp_lpspi)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_spi_${suite}_${model} tests/spi/spi_${suite}.c)
      target_compile_definitions(test_spi_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_spi_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_spi_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_spi_snapshot_${model})
    add_test(NAME spi-glue-${model} COMMAND test_spi_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_imx_adc)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_adc_${suite}_${model} tests/adc/adc_${suite}.c)
      target_compile_definitions(test_adc_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_adc_${suite}_${model} PRIVATE src/models tests)
      target_link_libraries(test_adc_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_adc_snapshot_${model})
    add_test(NAME adc-glue-${model} COMMAND test_adc_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_usdhc)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_sdhci_${suite}_${model} tests/sdhci/sdhci_${suite}.c)
      target_compile_definitions(test_sdhci_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_sdhci_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_sdhci_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_sdhci_snapshot_${model})
    add_test(NAME sdhci-glue-${model} COMMAND test_sdhci_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_lpi2c)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_i2c_${suite}_${model} tests/i2c/i2c_${suite}.c)
      target_compile_definitions(test_i2c_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_i2c_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_i2c_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_i2c_snapshot_${model})
    add_test(NAME i2c-glue-${model} COMMAND test_i2c_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_flexcan)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_can_${suite}_${model} tests/can/can_${suite}.c)
      target_compile_definitions(test_can_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_can_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_can_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_can_snapshot_${model})
    add_test(NAME can-glue-${model} COMMAND test_can_glue_${model})
  endforeach()
  foreach(model IN ITEMS bosch_bmp388)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_pressure_${suite}_${model} tests/pressure/pressure_${suite}.c)
      target_compile_definitions(test_pressure_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_pressure_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_pressure_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_pressure_snapshot_${model})
    add_test(NAME pressure-glue-${model} COMMAND test_pressure_glue_${model})
  endforeach()
  foreach(model IN ITEMS bosch_bmi088_accel bosch_bmi088_gyro)
    foreach(suite IN ITEMS glue snapshot)
      add_executable(test_imu_${suite}_${model} tests/imu/imu_${suite}.c)
      target_compile_definitions(test_imu_${suite}_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        GLUE="gen/${model}_glue.h" SNAPSHOT="gen/${model}_snapshot.h")
      target_include_directories(test_imu_${suite}_${model} PRIVATE src/models)
      target_link_libraries(test_imu_${suite}_${model} PRIVATE athrill_device)
    endforeach()
    add_test(NAME state-spec-${model} COMMAND test_imu_snapshot_${model})
    add_test(NAME imu-glue-${model} COMMAND test_imu_glue_${model})
  endforeach()
  foreach(model IN ITEMS nxp_imx_qtimer)
    add_executable(test_timer_snapshot_${model} tests/timer/reload_snapshot.c)
    target_compile_definitions(test_timer_snapshot_${model} PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES SNAPSHOT="gen/${model}_snapshot.h")
    target_link_libraries(test_timer_snapshot_${model} PRIVATE athrill_device)
    add_test(NAME state-spec-${model} COMMAND test_timer_snapshot_${model})
    add_executable(test_timer_glue_${model} tests/timer/reload_glue.c)
    target_compile_definitions(test_timer_glue_${model} PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES GLUE="gen/${model}_glue.h")
    target_link_libraries(test_timer_glue_${model} PRIVATE athrill_device)
    add_test(NAME timer-glue-${model} COMMAND test_timer_glue_${model})
  endforeach()
  foreach(model IN ITEMS am1808_uart bcm7271_uart pl011_uart nxp_lpuart)
    set(snapshot test_uart_snapshot_${model})
    set(snapshot_sources tests/uart/uart_world.c tests/uart/uart_snapshot.c)
    set(snapshot_defs ATHRILL_DEVICE_STANDALONE_TYPES SNAPSHOT="gen/${model}_snapshot.h")
    set(snapshot_model src/models/${model}.c)
    if(model MATCHES "am1808|bcm7271")
      list(APPEND snapshot_model src/models/uart_16550.c)
    endif()
    add_executable(${snapshot} ${snapshot_sources})
    target_compile_definitions(${snapshot} PRIVATE ${snapshot_defs})
    target_link_libraries(${snapshot} PRIVATE athrill_device)
    add_test(NAME uart-snapshot-${model} COMMAND ${snapshot})
    set(glue test_uart_glue_${model})
    add_executable(${glue} tests/uart/uart_world.c tests/uart/uart_glue.c tests/uart/uart_part.c)
    if(model MATCHES "am1808|bcm7271")
      target_sources(${glue} PRIVATE src/models/uart_16550.c)
    endif()
    target_compile_definitions(${glue} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES GLUE="gen/${model}_glue.h"
      MODEL="${model}.c")
    target_include_directories(${glue} PRIVATE include src src/models)
    target_link_libraries(${glue} PRIVATE ${ATHRILL_DEVICE_LIBM})
    add_test(NAME uart-glue-${model} COMMAND ${glue})
    if(ATHRILL_DEVICE_SANITIZERS)
      add_executable(${snapshot}_broken ${snapshot_sources} ${snapshot_model})
      target_compile_definitions(${snapshot}_broken PRIVATE ${snapshot_defs} BROKEN)
      target_include_directories(${snapshot}_broken PRIVATE include src src/models)
      target_compile_options(${snapshot}_broken PRIVATE -O1 ${state_sanitizers})
      target_link_options(${snapshot}_broken PRIVATE ${state_sanitizers})
      target_link_libraries(${snapshot}_broken PRIVATE ${ATHRILL_DEVICE_LIBM})
      add_test(NAME uart-snapshot-broken-${model} COMMAND ${snapshot}_broken)
    endif()
  endforeach()
  target_compile_definitions(test_state_bcm7271_uart PRIVATE BCM7271_UART)
  if(ATHRILL_DEVICE_SANITIZERS)
    target_compile_definitions(test_state_bcm7271_uart_broken PRIVATE BCM7271_UART)
  endif()
  if(NOT WIN32)
    # The bus between machines, without its configuration file
    set(bus_state_tests device_bus)
    if(ATHRILL_DEVICE_SANITIZERS)
      list(APPEND bus_state_tests device_bus_broken)
    endif()
    foreach(part IN LISTS bus_state_tests)
      add_executable(test_state_${part} tests/state/device_bus.c tests/state/part_check.c tests/state/device_bus_world.cpp
        src/can_frame.c)
      target_compile_features(test_state_${part} PRIVATE cxx_std_17)
      target_compile_definitions(test_state_${part} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
      target_include_directories(test_state_${part} PRIVATE include tests/state)
    endforeach()
    add_test(NAME state-spec-device_bus COMMAND test_state_device_bus)
    if(ATHRILL_DEVICE_SANITIZERS)
      target_compile_options(test_state_device_bus_broken PRIVATE -O1 ${state_sanitizers})
      target_link_options(test_state_device_bus_broken PRIVATE ${state_sanitizers})
      add_test(NAME state-broken-device_bus COMMAND "${Python3_EXECUTABLE}" -B
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/state/state_checks.py" $<TARGET_FILE:test_state_device_bus_broken>)
      set_tests_properties(state-broken-device_bus PROPERTIES SKIP_RETURN_CODE 77)
    endif()
    # The board's core, with and without the code that leaves out ticks
    add_library(test_state_runtime_model MODULE tests/state/runtime.c)
    target_compile_definitions(test_state_runtime_model PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES RUNTIME_PLUGIN)
    target_include_directories(test_state_runtime_model PRIVATE include tests/state)
    set(runtime_state_tests runtime runtime_no_skip)
    if(ATHRILL_DEVICE_SANITIZERS)
      list(APPEND runtime_state_tests runtime_broken)
    endif()
    foreach(part IN LISTS runtime_state_tests)
      add_executable(test_state_${part} tests/state/runtime.c tests/state/part_check.c src/athrill_device.c)
      add_dependencies(test_state_${part} test_state_runtime_model)
      target_compile_definitions(test_state_${part} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
        RUNTIME_MODEL="$<TARGET_FILE:test_state_runtime_model>")
      target_include_directories(test_state_${part} PRIVATE tests/state src src/net targets/stm32/config
        third_party/libfdt)
      target_link_libraries(test_state_${part} PRIVATE athrill_device)
    endforeach()
    target_compile_definitions(test_state_runtime PRIVATE ATHRILL_DEVICE_TICK_SKIP)
    add_test(NAME state-spec-runtime COMMAND test_state_runtime)
    add_test(NAME state-spec-runtime-no-skip COMMAND test_state_runtime_no_skip)
    if(ATHRILL_DEVICE_SANITIZERS)
      target_compile_definitions(test_state_runtime_broken PRIVATE ATHRILL_DEVICE_TICK_SKIP)
      target_compile_options(test_state_runtime_broken PRIVATE -O1 ${state_sanitizers})
      target_link_options(test_state_runtime_broken PRIVATE ${state_sanitizers})
      add_test(NAME state-broken-runtime COMMAND "${Python3_EXECUTABLE}" -B
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/state/state_checks.py" $<TARGET_FILE:test_state_runtime_broken>)
      set_tests_properties(state-broken-runtime PROPERTIES SKIP_RETURN_CODE 77)
    endif()
    set(ev3_state_sources tests/state/ev3_body.c tests/state/part_check.c
      ${robot_link_sources} ${ev3_sources} ${robot_state_sources})
    add_executable(test_state_ev3_body ${ev3_state_sources})
    add_test(NAME state-spec-ev3_body COMMAND test_state_ev3_body)
    set(ev3_state_targets test_state_ev3_body)
    if(ATHRILL_DEVICE_SANITIZERS)
      add_executable(test_state_ev3_body_broken ${ev3_state_sources})
      list(APPEND ev3_state_targets test_state_ev3_body_broken)
      target_compile_options(test_state_ev3_body_broken PRIVATE -O1 ${state_sanitizers})
      target_link_options(test_state_ev3_body_broken PRIVATE ${state_sanitizers})
      add_test(NAME state-broken-ev3_body COMMAND "${Python3_EXECUTABLE}" -B
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/state/state_checks.py" $<TARGET_FILE:test_state_ev3_body_broken>)
      set_tests_properties(state-broken-ev3_body PROPERTIES SKIP_RETURN_CODE 77)
    endif()
    foreach(target IN LISTS ev3_state_targets)
      target_compile_definitions(${target} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES HAKO_SENSOR_DEVICE_SNAPSHOT
        HAKO_ROBOT_RUNTIME_LINK)
      target_include_directories(${target} PRIVATE ${robot_includes} board/ev3/src tests/ev3)
      target_link_libraries(${target} PRIVATE Threads::Threads ${ATHRILL_DEVICE_LIBM} ${CMAKE_DL_LIBS})
    endforeach()
  endif()
  add_test(NAME state-spec-lines COMMAND "${Python3_EXECUTABLE}" -B
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/state/check_lines.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/docs/design/state" "${CMAKE_CURRENT_SOURCE_DIR}/tests/state")
  set_tests_properties(state-spec-lines PROPERTIES SKIP_RETURN_CODE 77)
  add_test(NAME state-spec-random COMMAND "${Python3_EXECUTABLE}" -B
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/state/check_random.py" "${CMAKE_CURRENT_SOURCE_DIR}/tests/state")
  if(WIN32)
    # The tests and the generated traceability tests use the same POSIX headers.
    include_directories(BEFORE ${ATHRILL_DEVICE_WINDOWS_COMPAT_DIRS})
  endif()

  target_compile_definitions(athrill_device PRIVATE ATHRILL_DEVICE_NET_TESTING)
  add_executable(test_net tests/test_net.c)
  target_link_libraries(test_net PRIVATE athrill_device Threads::Threads)
  target_include_directories(test_net PRIVATE src/net)
  if(WIN32)
    target_include_directories(test_net BEFORE PRIVATE compat/windows)
  endif()
  add_test(NAME net COMMAND test_net)
  set_tests_properties(net PROPERTIES TIMEOUT 30)
  add_test(NAME ethernet-user
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ethernet_user.py")
  set_tests_properties(ethernet-user PROPERTIES TIMEOUT 60)

  set(TEST_DTB_DIR "${CMAKE_CURRENT_BINARY_DIR}/tests/dtb")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/make_test_dtbs.py"
            "${TEST_DTB_DIR}"
    RESULT_VARIABLE TEST_DTB_RESULT)
  if(NOT TEST_DTB_RESULT EQUAL 0)
    message(FATAL_ERROR "test DTB generation failed")
  endif()
  file(GLOB_RECURSE TRACE_BOARD_DTBS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/boards/*.dtb")
  # Only the source DTBs re-run configure. The test DTBs below are written by
  # make_test_dtbs.py (a configure dependency itself) at configure time and
  # again by generate-test-dtbs at build time; as configure dependencies they
  # made Ninja re-run CMake after every build of generate-test-dtbs, forever.
  set(TRACE_SOURCE_DTBS ${TRACE_BOARD_DTBS})
  list(APPEND TRACE_BOARD_DTBS "${TEST_DTB_DIR}/adis16470.dtb")
  list(APPEND TRACE_BOARD_DTBS "${TEST_DTB_DIR}/icp201xx.dtb")
  list(APPEND TRACE_BOARD_DTBS "${TEST_DTB_DIR}/bmm150.dtb")
  set(TRACE_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/traceability")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/spi.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/i2c.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/uart.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/dt.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/dma.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/sd.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/pwm.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/gpio.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/spec/chips.yaml"
    "${CMAKE_CURRENT_SOURCE_DIR}/tools/dt_testgen.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/make_test_dtbs.py"
    # The tests are generated at configure time: a changed board DTB must
    # re-run it (the glob above only sees DTBs added or removed, #59).
    ${TRACE_SOURCE_DTBS})
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/dt_testgen.py"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/spi.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/i2c.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/uart.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/dt.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/dma.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/sd.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/pwm.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/gpio.yaml"
            --spec "${CMAKE_CURRENT_SOURCE_DIR}/spec/chips.yaml"
            --out "${TRACE_GENERATED_DIR}" ${TRACE_BOARD_DTBS}
    RESULT_VARIABLE TRACE_TESTGEN_RESULT
    ERROR_VARIABLE TRACE_TESTGEN_ERROR)
  if(NOT TRACE_TESTGEN_RESULT EQUAL 0)
    message(FATAL_ERROR "bus trace test generation failed: ${TRACE_TESTGEN_ERROR}")
  endif()
  include("${TRACE_GENERATED_DIR}/trace-tests.cmake")

  add_custom_target(generate-test-dtbs
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/make_test_dtbs.py"
            "${TEST_DTB_DIR}"
    BYPRODUCTS
      "${TEST_DTB_DIR}/valid.dtb" "${TEST_DTB_DIR}/overlap.dtb"
      "${TEST_DTB_DIR}/missing-provider.dtb" "${TEST_DTB_DIR}/cycle.dtb"
      "${TEST_DTB_DIR}/plugin.dtb" "${TEST_DTB_DIR}/order.dtb"
      "${TEST_DTB_DIR}/resources.dtb" "${TEST_DTB_DIR}/wiring.dtb"
      "${TEST_DTB_DIR}/fram.dtb"
      "${TEST_DTB_DIR}/barometer.dtb"
      "${TEST_DTB_DIR}/magnetometer.dtb"
      "${TEST_DTB_DIR}/bmm150.dtb"
      "${TEST_DTB_DIR}/gps.dtb"
      "${TEST_DTB_DIR}/imu.dtb"
      "${TEST_DTB_DIR}/adis16470.dtb"
      "${TEST_DTB_DIR}/icp201xx.dtb"
      "${TEST_DTB_DIR}/gpio.dtb"
      "${TEST_DTB_DIR}/exti.dtb"
      "${TEST_DTB_DIR}/stm32-pins.dtb"
      "${TEST_DTB_DIR}/timer-pwm.dtb"
      "${TEST_DTB_DIR}/pwm-beeper.dtb"
      "${TEST_DTB_DIR}/pwm-beeper-low.dtb"
      "${TEST_DTB_DIR}/pwm-beeper-plain.dtb"
      "${TEST_DTB_DIR}/pwm-beeper-timer.dtb"
      "${TEST_DTB_DIR}/timer-h7-pwm.dtb"
      "${TEST_DTB_DIR}/tick-skip-runtime.dtb"
      "${TEST_DTB_DIR}/tick-skip-contract.dtb"
      "${TEST_DTB_DIR}/sensor-host-no-wiring.dtb"
      "${TEST_DTB_DIR}/sensor-host-direct-wiring.dtb"
      "${TEST_DTB_DIR}/sensor-host-missing-plugin.dtb"
      "${TEST_DTB_DIR}/tick-skip-pwm.dtb"
      "${TEST_DTB_DIR}/tick-skip-dshot.dtb"
      "${TEST_DTB_DIR}/esc-fault-bypass.dtb"
      "${TEST_DTB_DIR}/esc-fault-none.dtb"
      "${TEST_DTB_DIR}/esc-fault-plugin.dtb"
      "${TEST_DTB_DIR}/esc-fault-missing.dtb"
      "${TEST_DTB_DIR}/esc-fault-not-fault.dtb"
      "${TEST_DTB_DIR}/dma-request.dtb"
      "${TEST_DTB_DIR}/range-scan.dtb"
      "${TEST_DTB_DIR}/screen-input.dtb"
      "${TEST_DTB_DIR}/two-screens.dtb"
      "${TEST_DTB_DIR}/disabled-provider.dtb"
      "${TEST_DTB_DIR}/duplicate-phandle.dtb"
      "${TEST_DTB_DIR}/duplicate-spi.dtb"
      "${TEST_DTB_DIR}/duplicate-i2c.dtb" "${TEST_DTB_DIR}/bad-reg.dtb"
      "${TEST_DTB_DIR}/overflow-reg.dtb"
      "${TEST_DTB_DIR}/overflow-ranges.dtb"
      "${TEST_DTB_DIR}/pci-ranges.dtb"
      "${TEST_DTB_DIR}/bad-three-cells.dtb"
      "${TEST_DTB_DIR}/bad-four-cells.dtb"
      "${TEST_DTB_DIR}/pcie-rp1.dtb"
      "${TEST_DTB_DIR}/rp1-uart.dtb"
      "${TEST_DTB_DIR}/rp1-gem.dtb"
      "${TEST_DTB_DIR}/rp1-gpio.dtb"
      "${TEST_DTB_DIR}/rp1-pwm.dtb"
      "${TEST_DTB_DIR}/rp1-ssi-dma.dtb"
      "${TEST_DTB_DIR}/dw-i2c.dtb"
      "${TEST_DTB_DIR}/dw-ssi.dtb"
      "${TEST_DTB_DIR}/rp1-outside.dtb"
      "${TEST_DTB_DIR}/rp1-bad-irq.dtb"
      "${TEST_DTB_DIR}/rp1-bad-provider.dtb"
      "${TEST_DTB_DIR}/mip.dtb"
      "${TEST_DTB_DIR}/mip-unknown.dtb"
      "${TEST_DTB_DIR}/mip-wrong-cells.dtb"
      "${TEST_DTB_DIR}/truncated.dtb"
      "${TEST_DTB_DIR}/bad-string-offset.dtb"
    VERBATIM)
  add_executable(test_runtime_isolation tests/test_runtime_isolation.c)
  target_compile_definitions(test_runtime_isolation PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_runtime_isolation PRIVATE src/net)
  target_link_libraries(test_runtime_isolation PRIVATE athrill_device Threads::Threads)
  if(MSVC)
    target_compile_options(test_runtime_isolation PRIVATE /experimental:c11atomics)
  endif()
  add_dependencies(test_runtime_isolation generate-test-dtbs)
  add_test(NAME runtime-isolation COMMAND test_runtime_isolation)
  set_tests_properties(runtime-isolation PROPERTIES TIMEOUT 120)

  add_executable(test_stm32_pins tests/test_stm32_pins.c)
  target_compile_definitions(test_stm32_pins PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_link_libraries(test_stm32_pins PRIVATE athrill_device)
  add_dependencies(test_stm32_pins generate-test-dtbs)
  foreach(check IN ITEMS analog other-pin mode-change port-reset output-edge irq-line software masks edge-choice short-write)
    add_test(NAME stm32f7-pins-${check} COMMAND test_stm32_pins f7 ${check})
    if(NOT check STREQUAL "short-write")
      add_test(NAME stm32h7-pins-${check} COMMAND test_stm32_pins h7 ${check})
    endif()
  endforeach()

  add_executable(test_clock_rate tests/test_clock_rate.c)
  target_include_directories(test_clock_rate PRIVATE include)
  add_test(NAME clock-rate COMMAND test_clock_rate)

  add_executable(test_runtime_rebuild tests/test_runtime_rebuild.c)
  target_compile_definitions(test_runtime_rebuild PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_runtime_rebuild PRIVATE src/models)
  target_link_libraries(test_runtime_rebuild PRIVATE athrill_device)
  add_dependencies(test_runtime_rebuild generate-test-dtbs)
  add_test(NAME runtime-rebuild COMMAND test_runtime_rebuild)

  add_executable(test_device_tree tests/test_device_tree.c tests/state_check.c)
  target_include_directories(test_device_tree PRIVATE src/models)
  target_compile_definitions(test_device_tree PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_link_libraries(test_device_tree PRIVATE athrill_device)
  add_dependencies(test_device_tree generate-test-dtbs)
  add_executable(test_sensor_host_config tests/test_sensor_host_config.c)
  target_compile_definitions(test_sensor_host_config PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_sensor_host_config PRIVATE athrill_device)
  add_dependencies(test_sensor_host_config generate-test-dtbs)
  add_test(NAME ADV-SENSOR-HOST-001.T1
    COMMAND test_sensor_host_config no-wiring
      "${TEST_DTB_DIR}/sensor-host-no-wiring.dtb"
      $<TARGET_FILE:athrill_hakoniwa_sensor>)
  set_tests_properties(ADV-SENSOR-HOST-001.T1 PROPERTIES
    PASS_REGULAR_EXPRESSION
      "HAKO_SENSOR_DEVICE_SENSORS is set, but no sensor chip value-source points to hakoniwa,sensor-instance")
  add_test(NAME ADV-SENSOR-HOST-002.T1
    COMMAND test_sensor_host_config direct-wiring
      "${TEST_DTB_DIR}/sensor-host-direct-wiring.dtb"
      $<TARGET_FILE:athrill_hakoniwa_sensor>)
  set_tests_properties(ADV-SENSOR-HOST-002.T1 PROPERTIES
    PASS_REGULAR_EXPRESSION
      "chip /gyroscope value-source points to hakoniwa,sensor-device while hakoniwa,sensor-instance nodes exist")
  add_test(NAME ADV-SENSOR-HOST-004.T1
    COMMAND test_sensor_host_config missing-plugin
      "${TEST_DTB_DIR}/sensor-host-missing-plugin.dtb"
      $<TARGET_FILE:athrill_hakoniwa_sensor>)
  set_tests_properties(ADV-SENSOR-HOST-004.T1 PROPERTIES
    PASS_REGULAR_EXPRESSION
      "DEVICE_CONFIG_DEVICE_PLUGIN_1 hakoniwa%2Csensor-instance=<same library as DEVICE_CONFIG_DEVICE_PLUGIN_0>")

  add_executable(test_bindings tests/test_bindings.c)
  target_compile_definitions(test_bindings PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_bindings PRIVATE athrill_device)
  add_test(NAME bindings COMMAND test_bindings)
  add_executable(test_rotor_fault_file tests/test_rotor_fault_file.c board/common/src/hako_sensor_rotor_fault.c)
  target_include_directories(test_rotor_fault_file PRIVATE board/common/src)
  add_test(NAME rotor-fault-file COMMAND test_rotor_fault_file)
  add_executable(test_bindings_conformance tests/test_bindings_conformance.c)
  target_compile_definitions(test_bindings_conformance PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
    ATHRILL_TEST_BINDINGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/spec/bindings")
  target_link_libraries(test_bindings_conformance PRIVATE athrill_device ${ATHRILL_DEVICE_YAML})
  add_test(NAME bindings-conformance COMMAND test_bindings_conformance)

  add_executable(test_stm32_dmamux tests/test_stm32_dmamux.c)
  target_compile_definitions(test_stm32_dmamux PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_dmamux PRIVATE src/models)
  target_link_libraries(test_stm32_dmamux PRIVATE athrill_device)
  add_test(NAME stm32-dmamux COMMAND test_stm32_dmamux)
  add_executable(test_stm32_dma tests/test_stm32_dma.c)
  target_compile_definitions(test_stm32_dma PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_dma PRIVATE src/models)
  target_link_libraries(test_stm32_dma PRIVATE athrill_device)
  add_test(NAME stm32-dma COMMAND test_stm32_dma)
  add_executable(test_dma_errors tests/test_dma_errors.c)
  target_compile_definitions(test_dma_errors PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_dma_errors PRIVATE src/models)
  target_link_libraries(test_dma_errors PRIVATE athrill_device)
  add_test(NAME dma-errors COMMAND test_dma_errors)
  add_executable(test_stm32_sdmmc tests/test_stm32_sdmmc.c)
  target_compile_definitions(test_stm32_sdmmc PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_sdmmc PRIVATE src/models)
  target_link_libraries(test_stm32_sdmmc PRIVATE athrill_device)
  add_test(NAME stm32-sdmmc COMMAND test_stm32_sdmmc)
  add_executable(test_sdmmc_errors tests/test_sdmmc_errors.c)
  target_compile_definitions(test_sdmmc_errors PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_sdmmc_errors PRIVATE src/models)
  target_link_libraries(test_sdmmc_errors PRIVATE athrill_device)
  add_test(NAME sdmmc-errors COMMAND test_sdmmc_errors)
  add_executable(test_register_block tests/test_register_block.c)
  target_compile_definitions(test_register_block PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_register_block PRIVATE src/models)
  target_link_libraries(test_register_block PRIVATE athrill_device)
  add_test(NAME register-block COMMAND test_register_block)
  add_test(NAME ADV-DT-006.T1 COMMAND test_register_block)
  add_test(NAME ADV-DT-006.T2 COMMAND test_register_block)
  foreach(model IN ITEMS register_block am1808_control am1808_gpio am1808_timer stm32_dma stm32_gpio stm32_uart stm32_spi stm32_sdmmc stm32_i2c stm32_tim stm32_iwdg stm32_adc stm32_fdcan
	ist8310 ms5611 fm25v02 eeprom_24lc64)
    add_executable(test_${model}_state tests/test_${model}_state.c tests/state_check.c)
    target_compile_definitions(test_${model}_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model}_state PRIVATE src/models src/net)
    target_link_libraries(test_${model}_state PRIVATE athrill_device)
    add_test(NAME ${model}-state COMMAND test_${model}_state)
  endforeach()
  foreach(model IN ITEMS aintc esp32c3_intmtx esp32s3_intmtx am1808 am1808_edma am1808_spi am1808_mmc am1808_pruss am1808_mcasp am1808_pwm)
    add_executable(test_${model} tests/test_${model}.c)
    target_compile_definitions(test_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model} PRIVATE src/models)
    target_link_libraries(test_${model} PRIVATE athrill_device)
    add_test(NAME ${model} COMMAND test_${model})
  endforeach()

  foreach(model IN ITEMS am1808_spi ads7957 st7586s icm42688p icm20689 bmi055)
    add_executable(test_${model}_state tests/test_${model}_state.c tests/state_check.c)
    target_compile_definitions(test_${model}_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model}_state PRIVATE src/models src/net)
    target_link_libraries(test_${model}_state PRIVATE athrill_device)
    add_test(NAME ${model}-state COMMAND test_${model}_state)
  endforeach()

  foreach(model IN ITEMS am1808_spi am1808_mmc am1808_pruss am1808_mcasp am1808_pwm)
    target_compile_definitions(test_${model} PRIVATE
      EV3_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/lego-ev3/ev3.dtb")
  endforeach()

  foreach(model IN ITEMS am1808_edma am1808_mmc)
    add_executable(test_${model}_state tests/test_${model}_state.c tests/state_check.c)
    target_compile_definitions(test_${model}_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model}_state PRIVATE src src/models)
    target_link_libraries(test_${model}_state PRIVATE athrill_device)
    add_test(NAME ${model}-state COMMAND test_${model}_state)
  endforeach()
  add_executable(test_am1808_pruss_state tests/test_am1808_pruss_state.c tests/state_check.c)
  target_compile_definitions(test_am1808_pruss_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_am1808_pruss_state PRIVATE src/models)
  target_link_libraries(test_am1808_pruss_state PRIVATE athrill_device)
  add_test(NAME am1808-pruss-state COMMAND test_am1808_pruss_state)

  add_executable(test_pwm_beeper tests/test_pwm_beeper.c)
  target_compile_definitions(test_pwm_beeper PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_pwm_beeper PRIVATE src/models)
  target_link_libraries(test_pwm_beeper PRIVATE athrill_device)
  add_dependencies(test_pwm_beeper generate-test-dtbs)
  add_test(NAME pwm-beeper COMMAND test_pwm_beeper)

  foreach(model IN ITEMS am1808_pwm pwm_beeper gpio_keys)
    add_executable(test_${model}_state tests/test_${model}_state.c tests/state_check.c)
    target_compile_definitions(test_${model}_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model}_state PRIVATE src/models)
    target_link_libraries(test_${model}_state PRIVATE athrill_device)
    add_test(NAME ${model}-state COMMAND test_${model}_state)
  endforeach()

  add_executable(test_ev3_screen tests/test_ev3_screen.c tests/state_check.c)
  target_compile_definitions(test_ev3_screen PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES ATHRILL_DEVICE_NET_TESTING
    EV3_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/lego-ev3/ev3.dtb"
    TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_ev3_screen PRIVATE src/models src/net)
  target_link_libraries(test_ev3_screen PRIVATE athrill_device)
  add_dependencies(test_ev3_screen generate-test-dtbs)
  add_test(NAME ev3-screen COMMAND test_ev3_screen)
  add_executable(test_ev3_sensors tests/test_ev3_sensors.c)
  target_compile_definitions(test_ev3_sensors PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES EV3_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/lego-ev3/ev3.dtb")
  target_include_directories(test_ev3_sensors PRIVATE src/models)
  target_link_libraries(test_ev3_sensors PRIVATE athrill_device)
  add_test(NAME ev3-sensors COMMAND test_ev3_sensors)
  foreach(model IN ITEMS am1808_uart am1808_mcasp ev3_uart_sensor ublox_m8 pwm_actuator bench_sensor dshot_esc)
    add_executable(test_${model}_state tests/test_${model}_state.c tests/state_check.c)
    target_compile_definitions(test_${model}_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model}_state PRIVATE src/models)
    target_link_libraries(test_${model}_state PRIVATE athrill_device)
    add_test(NAME ${model}-state COMMAND test_${model}_state)
  endforeach()
  if(TARGET athrill_ev3)
    add_executable(test_ev3_drive tests/test_ev3_drive.c)
    target_compile_definitions(test_ev3_drive PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
      EV3_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/lego-ev3/ev3.dtb")
    target_include_directories(test_ev3_drive PRIVATE src/models)
    target_link_libraries(test_ev3_drive PRIVATE athrill_device)
    add_dependencies(test_ev3_drive athrill_ev3)
  endif()
  set_tests_properties(ev3-screen PROPERTIES TIMEOUT 30)

  add_executable(test_riscv_mtimer tests/test_riscv_mtimer.c)
  target_compile_definitions(test_riscv_mtimer PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_riscv_mtimer PRIVATE src/models)
  target_link_libraries(test_riscv_mtimer PRIVATE athrill_device)
  add_test(NAME riscv-mtimer COMMAND test_riscv_mtimer)
  add_executable(test_wdt_timer tests/test_wdt_timer.c)
  target_compile_definitions(test_wdt_timer PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_wdt_timer PRIVATE src/models)
  target_link_libraries(test_wdt_timer PRIVATE athrill_device)
  add_test(NAME wdt-timer COMMAND test_wdt_timer)
  add_executable(test_iwdg tests/test_iwdg.c)
  target_compile_definitions(test_iwdg PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_iwdg PRIVATE src/models)
  target_link_libraries(test_iwdg PRIVATE athrill_device)
  add_test(NAME iwdg COMMAND test_iwdg)
  foreach(_model IN ITEMS bxcan fdcan)
    add_executable(test_stm32_${_model} tests/test_stm32_${_model}.c)
    target_compile_definitions(test_stm32_${_model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_stm32_${_model} PRIVATE src/models)
    target_link_libraries(test_stm32_${_model} PRIVATE athrill_device)
    add_test(NAME stm32-${_model} COMMAND test_stm32_${_model})
  endforeach()
  add_executable(test_pl011_uart tests/test_pl011_uart.c)
  target_compile_definitions(test_pl011_uart PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_pl011_uart PRIVATE src/models)
  target_link_libraries(test_pl011_uart PRIVATE athrill_device)
  add_test(NAME pl011-uart COMMAND test_pl011_uart)
  add_executable(test_pl011_registers tests/test_pl011_registers.c)
  target_compile_definitions(test_pl011_registers PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_pl011_registers PRIVATE src/models)
  target_link_libraries(test_pl011_registers PRIVATE athrill_device)
  add_test(NAME pl011-registers COMMAND test_pl011_registers)
  add_executable(test_pl011_input tests/test_pl011_input.c tests/state_check.c)
  target_compile_definitions(test_pl011_input PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_pl011_input PRIVATE src/models)
  target_link_libraries(test_pl011_input PRIVATE athrill_device)
  add_test(NAME pl011-input COMMAND test_pl011_input)
  add_executable(test_pl011_state tests/test_pl011_state.c tests/state_check.c)
  target_compile_definitions(test_pl011_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_pl011_state PRIVATE src/models)
  target_link_libraries(test_pl011_state PRIVATE athrill_device)
  add_test(NAME pl011-state COMMAND test_pl011_state)
  add_executable(test_uart_16550 tests/test_uart_16550.c)
  target_compile_definitions(test_uart_16550 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_uart_16550 PRIVATE src/models)
  target_link_libraries(test_uart_16550 PRIVATE athrill_device)
  add_test(NAME uart-16550 COMMAND test_uart_16550)
  foreach(model bcm7271_uart bcm2835_aux esp32c3_uart esp32c3_flash esp32c3_sha esp32c3_systimer esp32c3_rtc_cntl esp32c3_system esp32c3_timg esp32s3_parts uart_flow esp32_vhci bcm_bt bcm_bt_patch hci hci_init le_link le_connection)
    add_executable(test_${model} tests/test_${model}.c)
    target_compile_definitions(test_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model} PRIVATE src/models)
    target_link_libraries(test_${model} PRIVATE athrill_device)
    string(REPLACE "_" "-" name "${model}")
    add_test(NAME ${name} COMMAND test_${model})
  endforeach()
  target_sources(test_esp32c3_uart PRIVATE tests/state_check.c)
  target_compile_definitions(test_esp32c3_uart PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32c3_uart generate-test-dtbs)
  target_compile_definitions(test_esp32c3_flash PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_compile_definitions(test_esp32c3_sha PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_compile_definitions(test_esp32c3_systimer PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_compile_definitions(test_esp32c3_rtc_cntl PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_compile_definitions(test_esp32c3_system PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_sources(test_esp32c3_system PRIVATE tests/state_check.c)
  target_compile_definitions(test_esp32c3_timg PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32c3_flash generate-test-dtbs)
  add_dependencies(test_esp32c3_sha generate-test-dtbs)
  add_dependencies(test_esp32c3_systimer generate-test-dtbs)
  add_dependencies(test_esp32c3_rtc_cntl generate-test-dtbs)
  add_dependencies(test_esp32c3_system generate-test-dtbs)
  add_dependencies(test_esp32c3_timg generate-test-dtbs)
  target_compile_definitions(test_esp32s3_parts PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}"
    BOARD_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/esp32s3/esp32s3.dtb")
  add_dependencies(test_esp32s3_parts generate-test-dtbs)
  target_compile_definitions(test_state_esp32c3_flash PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_state_esp32c3_flash generate-test-dtbs)
  if(TARGET test_state_esp32c3_flash_broken)
    target_compile_definitions(test_state_esp32c3_flash_broken PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
    add_dependencies(test_state_esp32c3_flash_broken generate-test-dtbs)
  endif()
  target_compile_definitions(test_state_esp32s3_flash PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_state_esp32s3_flash generate-test-dtbs)
  if(TARGET test_state_esp32s3_flash_broken)
    target_compile_definitions(test_state_esp32s3_flash_broken PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
    add_dependencies(test_state_esp32s3_flash_broken generate-test-dtbs)
  endif()
  add_executable(test_virtio_net tests/test_virtio_net.c)
  target_compile_definitions(test_virtio_net PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_virtio_net PRIVATE src/models src/net)
  target_link_libraries(test_virtio_net PRIVATE athrill_device)
  add_test(NAME virtio-net COMMAND test_virtio_net)
  add_executable(test_cadence_gem tests/test_cadence_gem.c)
  target_compile_definitions(test_cadence_gem PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_cadence_gem PRIVATE src/models src/net)
  target_link_libraries(test_cadence_gem PRIVATE athrill_device)
  add_test(NAME cadence-gem COMMAND test_cadence_gem)

  add_executable(test_virtio_block tests/test_virtio_block.c)
  target_compile_definitions(test_virtio_block PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_virtio_block PRIVATE src/models)
  target_link_libraries(test_virtio_block PRIVATE athrill_device)
  add_test(NAME virtio-block COMMAND test_virtio_block)

  add_executable(test_disk_changes tests/test_disk_changes.c tests/state_check.c)
  target_compile_definitions(test_disk_changes PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_disk_changes PRIVATE src/models)
  target_link_libraries(test_disk_changes PRIVATE athrill_device)
  add_test(NAME disk-changes COMMAND test_disk_changes)
  add_executable(test_input_list tests/test_input_list.c tests/state_check.c)
  target_compile_definitions(test_input_list PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_input_list PRIVATE src/models)
  target_link_libraries(test_input_list PRIVATE athrill_device)
  add_test(NAME input-list COMMAND test_input_list)
  add_executable(test_sdcard_large tests/test_sdcard_large.c)
  target_compile_definitions(test_sdcard_large PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_sdcard_large PRIVATE src/models)
  target_link_libraries(test_sdcard_large PRIVATE athrill_device)
  add_test(NAME sdcard-large COMMAND test_sdcard_large)
  add_executable(test_nxp_flexio tests/test_nxp_flexio.c)
  target_compile_definitions(test_nxp_flexio PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_nxp_flexio PRIVATE src/models)
  target_link_libraries(test_nxp_flexio PRIVATE athrill_device)
  add_test(NAME state-spec-nxp_flexio COMMAND test_nxp_flexio)
  add_executable(test_nxp_flexcan tests/test_nxp_flexcan.c)
  target_compile_definitions(test_nxp_flexcan PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_nxp_flexcan PRIVATE src/models)
  target_link_libraries(test_nxp_flexcan PRIVATE athrill_device)
  add_test(NAME nxp-flexcan COMMAND test_nxp_flexcan)
  add_executable(test_nxp_imx_adc tests/test_nxp_imx_adc.c)
  target_compile_definitions(test_nxp_imx_adc PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_nxp_imx_adc PRIVATE src/models)
  target_link_libraries(test_nxp_imx_adc PRIVATE athrill_device)
  add_test(NAME nxp-imx-adc COMMAND test_nxp_imx_adc)
  add_executable(test_bosch_bmi088 tests/test_bosch_bmi088.c)
  target_compile_definitions(test_bosch_bmi088 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bosch_bmi088 PRIVATE src/models)
  target_link_libraries(test_bosch_bmi088 PRIVATE athrill_device)
  add_test(NAME state-spec-bosch_bmi088 COMMAND test_bosch_bmi088)
  add_executable(test_bcm2835_gpio tests/test_bcm2835_gpio.c)
  target_compile_definitions(test_bcm2835_gpio PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bcm2835_gpio PRIVATE src/models)
  target_link_libraries(test_bcm2835_gpio PRIVATE athrill_device)
  add_test(NAME bcm2835-gpio COMMAND test_bcm2835_gpio)

  add_executable(test_brcmstb_gpio tests/test_brcmstb_gpio.c)
  target_compile_definitions(test_brcmstb_gpio PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_brcmstb_gpio PRIVATE src/models)
  target_link_libraries(test_brcmstb_gpio PRIVATE athrill_device)
  add_test(NAME brcmstb-gpio COMMAND test_brcmstb_gpio)
  add_executable(test_bcm2835_spi tests/test_bcm2835_spi.c)
  target_compile_definitions(test_bcm2835_spi PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bcm2835_spi PRIVATE src/models)
  target_link_libraries(test_bcm2835_spi PRIVATE athrill_device)
  add_test(NAME bcm2835-spi COMMAND test_bcm2835_spi)
  add_executable(test_dma_request_order tests/test_dma_request_order.c)
  target_compile_definitions(test_dma_request_order PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_dma_request_order PRIVATE src/models)
  target_link_libraries(test_dma_request_order PRIVATE athrill_device)
  add_test(NAME dma-request-order-stm32-uart COMMAND test_dma_request_order stm32-uart)
  add_test(NAME dma-request-order-bcm2835-spi COMMAND test_dma_request_order bcm2835-spi)
  add_test(NAME dma-request-order-stm32h7-spi COMMAND test_dma_request_order stm32h7-spi)
  add_executable(test_bcm2835_i2c tests/test_bcm2835_i2c.c)
  target_compile_definitions(test_bcm2835_i2c PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bcm2835_i2c PRIVATE src/models)
  target_link_libraries(test_bcm2835_i2c PRIVATE athrill_device)
  add_test(NAME bcm2835-i2c COMMAND test_bcm2835_i2c)
  add_executable(test_bcm2835_pwm tests/test_bcm2835_pwm.c)
  target_compile_definitions(test_bcm2835_pwm PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bcm2835_pwm PRIVATE src/models)
  target_link_libraries(test_bcm2835_pwm PRIVATE athrill_device)
  add_test(NAME bcm2835-pwm COMMAND test_bcm2835_pwm)
  add_executable(test_bcm2835_mailbox tests/test_bcm2835_mailbox.c)
  target_compile_definitions(test_bcm2835_mailbox PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bcm2835_mailbox PRIVATE src/models)
  target_link_libraries(test_bcm2835_mailbox PRIVATE athrill_device)
  add_test(NAME bcm2835-mailbox COMMAND test_bcm2835_mailbox)
  add_executable(test_screen_vnc tests/test_screen_vnc.c)
  target_compile_definitions(test_screen_vnc PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES ATHRILL_DEVICE_NET_TESTING)
  target_include_directories(test_screen_vnc PRIVATE src/models src/net tests)
  target_link_libraries(test_screen_vnc PRIVATE athrill_device)
  add_test(NAME screen-vnc COMMAND test_screen_vnc)
  set_tests_properties(screen-vnc PROPERTIES TIMEOUT 30)
  foreach(model bcm2835_sdhost bcm2835_sdhci bcm2711_emmc2 sdio_card sdio_transfer sdhci_dma brcm_backplane brcm_boot
      sdpcm bcdc brcm_scan brcm_join brcm_data brcmstb_rescal brcmstb_reset bcm2712_mip bcm2712_pcie pci_config rp1
      rp1_gpio esp32_gpio esp32_spi esp32_gdma esp32_adc esp32_ledc esp32_i2c rp1_pwm dw_i2c dw_ssi dw_axi_dmac esp32_wifi)
    string(REPLACE "_" "-" test_name ${model})
    add_executable(test_${model} tests/test_${model}.c)
    target_compile_definitions(test_${model} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_${model} PRIVATE src/models)
    target_link_libraries(test_${model} PRIVATE athrill_device)
    if(model STREQUAL "esp32_gdma")
      add_test(NAME ${test_name} COMMAND test_${model} $<TARGET_FILE:test_plugin_dma>)
    else()
      add_test(NAME ${test_name} COMMAND test_${model})
    endif()
  endforeach()
  target_compile_definitions(test_esp32_gpio PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32_gpio generate-test-dtbs)
  target_compile_definitions(test_esp32_spi PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32_spi generate-test-dtbs)
  target_compile_definitions(test_esp32_gdma PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32_gdma generate-test-dtbs test_plugin_dma)
  target_compile_definitions(test_esp32_adc PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32_adc generate-test-dtbs)
  target_compile_definitions(test_esp32_ledc PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32_ledc generate-test-dtbs)
  target_compile_definitions(test_esp32_i2c PRIVATE TEST_DTB_DIR="${TEST_DTB_DIR}")
  add_dependencies(test_esp32_i2c generate-test-dtbs)
  add_executable(test_state_bcm2712_pcie tests/state/bcm2712_pcie.c tests/state_check.c)
  target_compile_definitions(test_state_bcm2712_pcie PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_state_bcm2712_pcie PRIVATE tests src/models)
  target_link_libraries(test_state_bcm2712_pcie PRIVATE athrill_device)
  add_test(NAME state-spec-bcm2712_pcie COMMAND test_state_bcm2712_pcie port)
  add_test(NAME state-spec-rp1 COMMAND test_state_bcm2712_pcie rp1)

  add_executable(test_bcm2835_usb tests/test_bcm2835_usb.c)
  target_compile_definitions(test_bcm2835_usb PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES ATHRILL_DEVICE_NET_TESTING TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_bcm2835_usb PRIVATE src/models src/net)
  target_link_libraries(test_bcm2835_usb PRIVATE athrill_device)
  add_dependencies(test_bcm2835_usb generate-test-dtbs)
  add_test(NAME bcm2835-usb COMMAND test_bcm2835_usb)
  set_tests_properties(bcm2835-usb PROPERTIES TIMEOUT 30)
  add_executable(test_usb_acm tests/test_usb_acm.c tests/state_check.c)
  target_compile_definitions(test_usb_acm PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_usb_acm PRIVATE src/models)
  target_link_libraries(test_usb_acm PRIVATE athrill_device)
  add_test(NAME usb-acm COMMAND test_usb_acm)
  add_executable(test_xhci tests/test_xhci.c)
  target_compile_definitions(test_xhci PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_xhci PRIVATE src/models)
  target_link_libraries(test_xhci PRIVATE athrill_device)
  add_dependencies(test_xhci generate-test-dtbs)
  add_test(NAME xhci COMMAND test_xhci)
  set_tests_properties(xhci PROPERTIES TIMEOUT 10)

  # The helper alone, as a target with CAN controllers of its own uses it.
  add_executable(test_can_frame tests/test_can_frame.c src/can_frame.c)
  target_include_directories(test_can_frame PRIVATE include)
  add_test(NAME can-frame COMMAND test_can_frame)
  add_executable(test_mcp2515 tests/test_mcp2515.c)
  target_compile_definitions(test_mcp2515 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_mcp2515 PRIVATE src/models)
  target_link_libraries(test_mcp2515 PRIVATE athrill_device)
  add_test(NAME mcp2515 COMMAND test_mcp2515)
  add_executable(test_wifi_cable tests/test_wifi_cable.c)
  target_compile_definitions(test_wifi_cable PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_wifi_cable PRIVATE src/models src/net)
  target_link_libraries(test_wifi_cable PRIVATE athrill_device)
  if(WIN32)
    target_include_directories(test_wifi_cable BEFORE PRIVATE compat/windows)
  endif()
  if(MSVC)
    target_compile_options(test_wifi_cable PRIVATE /experimental:c11atomics)
  endif()
  add_test(NAME wifi-cable COMMAND test_wifi_cable)
  set_tests_properties(wifi-cable PROPERTIES TIMEOUT 30)
  add_executable(test_w5500 tests/test_w5500.c)
  target_compile_definitions(test_w5500 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_w5500 PRIVATE src/models src/net)
  target_link_libraries(test_w5500 PRIVATE athrill_device)
  add_test(NAME w5500 COMMAND test_w5500)
  add_executable(test_bcm2835_pm tests/test_bcm2835_pm.c)
  target_compile_definitions(test_bcm2835_pm PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bcm2835_pm PRIVATE src/models)
  target_link_libraries(test_bcm2835_pm PRIVATE athrill_device)
  add_test(NAME bcm2835-pm COMMAND test_bcm2835_pm)
  add_executable(test_raspimouse_sensors tests/test_raspimouse_sensors.c)
  target_compile_definitions(test_raspimouse_sensors PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_raspimouse_sensors PRIVATE src/models)
  target_link_libraries(test_raspimouse_sensors PRIVATE athrill_device)
  add_test(NAME raspimouse-sensors COMMAND test_raspimouse_sensors)
  add_executable(test_raspimouse_body tests/test_raspimouse_body.c board/raspimouse/src/raspimouse_body.c
    board/common/src/hako_sensor_physics_module.c)
  target_compile_definitions(test_raspimouse_body PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_raspimouse_body PRIVATE include board/raspimouse/src board/common/src)
  target_link_libraries(test_raspimouse_body PRIVATE Threads::Threads)
  if(NOT WIN32)
    target_link_libraries(test_raspimouse_body PRIVATE m)
  endif()
  add_test(NAME raspimouse-body COMMAND test_raspimouse_body)
  # A fake Runtime with the declarations that the link uses
  set(ev3_fake_sources tests/ev3/fake_runtime.c ${robot_link_sources} ${ev3_sources})
  add_executable(test_ev3_body tests/test_ev3_body.c tests/ev3/test_parallel.c ${ev3_fake_sources}
    board/raspimouse/src/raspimouse_world.c)
  target_include_directories(test_ev3_body PRIVATE board/raspimouse/src)
  add_library(test_ev3_plugin MODULE ${ev3_fake_sources})
  target_compile_definitions(test_ev3_body PRIVATE HAKO_ROBOT_RUNTIME_LINK)
  foreach(target IN ITEMS test_ev3_body test_ev3_plugin)
    target_compile_definitions(${target} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(${target} PRIVATE ${robot_includes} board/ev3/src tests/ev3)
    target_link_libraries(${target} PRIVATE Threads::Threads ${ATHRILL_DEVICE_LIBM} ${CMAKE_DL_LIBS})
  endforeach()
  add_dependencies(test_ev3_sensors test_ev3_plugin)
  add_test(NAME ev3-body-ports COMMAND test_ev3_sensors $<TARGET_FILE:test_ev3_plugin>)
  add_test(NAME ev3-body COMMAND test_ev3_body)
  add_test(NAME ev3-body-parallel COMMAND test_ev3_body parallel)
  set_tests_properties(ev3-body-parallel PROPERTIES TIMEOUT 30)

  add_executable(test_athrill_uart_common tests/test_athrill_uart_common.c)
  target_compile_definitions(test_athrill_uart_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_uart_common PRIVATE src/models)
  target_link_libraries(test_athrill_uart_common PRIVATE athrill_device)
  add_test(NAME athrill-uart-common COMMAND test_athrill_uart_common)

  add_executable(test_athrill_gpio_common tests/test_athrill_gpio_common.c)
  target_compile_definitions(test_athrill_gpio_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_gpio_common PRIVATE src/models include)
  add_test(NAME athrill-gpio-common COMMAND test_athrill_gpio_common)
  add_executable(test_athrill_dma_descriptor_common tests/test_athrill_dma_descriptor_common.c)
  target_compile_definitions(test_athrill_dma_descriptor_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_dma_descriptor_common PRIVATE src/models include)
  add_test(NAME athrill-dma-descriptor-common COMMAND test_athrill_dma_descriptor_common)
  add_executable(test_bench_sensor_tilt tests/test_bench_sensor_tilt.c)
  target_compile_definitions(test_bench_sensor_tilt PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bench_sensor_tilt PRIVATE src/models)
  target_link_libraries(test_bench_sensor_tilt PRIVATE athrill_device)
  add_test(NAME bench-sensor-tilt COMMAND test_bench_sensor_tilt)
  add_executable(test_athrill_adc_common tests/test_athrill_adc_common.c)
  target_compile_definitions(test_athrill_adc_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_adc_common PRIVATE src/models include tests)
  target_link_libraries(test_athrill_adc_common PRIVATE athrill_device)
  add_test(NAME athrill-adc-common COMMAND test_athrill_adc_common)
  add_executable(test_athrill_spi_fifo_common tests/test_athrill_spi_fifo_common.c)
  target_compile_definitions(test_athrill_spi_fifo_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_spi_fifo_common PRIVATE src/models include)
  add_test(NAME athrill-spi-fifo-common COMMAND test_athrill_spi_fifo_common)
  add_executable(test_athrill_sdhci_common tests/test_athrill_sdhci_common.c src/protocol_sd.c)
  target_compile_definitions(test_athrill_sdhci_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_sdhci_common PRIVATE src/models include)
  add_test(NAME athrill-sdhci-common COMMAND test_athrill_sdhci_common)
  add_executable(test_athrill_i2c_fifo_common tests/test_athrill_i2c_fifo_common.c)
  target_compile_definitions(test_athrill_i2c_fifo_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_i2c_fifo_common PRIVATE src/models include)
  add_test(NAME athrill-i2c-fifo-common COMMAND test_athrill_i2c_fifo_common)
  add_executable(test_athrill_pressure_common tests/test_athrill_pressure_common.c)
  target_compile_definitions(test_athrill_pressure_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_pressure_common PRIVATE src/models include)
  if(NOT WIN32)
    target_link_libraries(test_athrill_pressure_common PRIVATE m)
  endif()
  add_test(NAME athrill-pressure-common COMMAND test_athrill_pressure_common)
  add_executable(test_athrill_imu_common tests/test_athrill_imu_common.c src/models/imu_filter.c src/models/chip_rates.c
    src/models/mount_rotation.c)
  target_compile_definitions(test_athrill_imu_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_imu_common PRIVATE src/models include)
  if(NOT WIN32)
    target_link_libraries(test_athrill_imu_common PRIVATE m)
  endif()
  add_test(NAME athrill-imu-common COMMAND test_athrill_imu_common)
  add_executable(test_athrill_timer_common tests/test_athrill_timer_common.c)
  target_compile_definitions(test_athrill_timer_common PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_timer_common PRIVATE src/models include)
  add_test(NAME athrill-timer-common COMMAND test_athrill_timer_common)
  add_executable(test_athrill_timer_free tests/test_athrill_timer_free.c)
  target_compile_definitions(test_athrill_timer_free PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_timer_free PRIVATE src/models include)
  add_test(NAME athrill-timer-free COMMAND test_athrill_timer_free)
  add_executable(test_athrill_timer_reload tests/test_athrill_timer_reload.c)
  target_compile_definitions(test_athrill_timer_reload PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_athrill_timer_reload PRIVATE src/models include)
  add_test(NAME athrill-timer-reload COMMAND test_athrill_timer_reload)
  add_executable(test_shakti_uart tests/test_shakti_uart.c)
  target_compile_definitions(test_shakti_uart PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_shakti_uart PRIVATE src/models)
  target_link_libraries(test_shakti_uart PRIVATE athrill_device)
  add_test(NAME shakti-uart COMMAND test_shakti_uart)
  add_executable(test_hako_sensor_registers tests/test_hako_sensor_registers.c
    board/common/src/hako_sensor_registers_model.c board/common/src/hako_sensor_device.c)
  target_compile_definitions(test_hako_sensor_registers PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES ATHRILL_HAKONIWA_PASSIVE)
  target_include_directories(test_hako_sensor_registers PRIVATE
    include board/common/src board/common/include tests)
  add_test(NAME hako-sensor-registers COMMAND test_hako_sensor_registers)
  if(NOT WIN32)
    # #165: the linked sensor models (no ATHRILL_HAKONIWA_PASSIVE) against a
    # scripted link: a link that can give no more samples ends the run.
    add_executable(test_hako_sensor_link_state tests/test_hako_sensor_link_state.c
      board/common/src/hako_sensor_device_model.c
      board/common/src/hako_sensor_history.c
      board/common/src/hako_sensor_registers_model.c
      board/common/src/hako_sensor_instance_model.c
      board/common/src/hako_sensor_device.c)
    target_link_libraries(test_hako_sensor_link_state PRIVATE Threads::Threads)
    target_compile_definitions(test_hako_sensor_link_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
    target_include_directories(test_hako_sensor_link_state PRIVATE
      include board/common/src board/common/include tests)
    add_test(NAME hako-sensor-link-state COMMAND test_hako_sensor_link_state)
    set_tests_properties(hako-sensor-link-state PROPERTIES TIMEOUT 30)
    # athrill3 --physics: the conductor takes a small world on, the device hands out its samples
    add_executable(test_hako_sensor_physics tests/test_hako_sensor_physics.c
      board/common/src/hako_sensor_device_model.c
      board/common/src/hako_sensor_physics_module.c
      board/common/src/hako_sensor_history.c
      board/common/src/hako_sensor_registers_model.c
      board/common/src/hako_sensor_instance_model.c
      board/common/src/hako_sensor_device.c)
    target_link_libraries(test_hako_sensor_physics PRIVATE Threads::Threads)
    target_compile_definitions(test_hako_sensor_physics PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES HAKO_SENSOR_DEVICE_INPROC)
    target_include_directories(test_hako_sensor_physics PRIVATE
      include board/common/src board/common/include tests)
    add_test(NAME hako-sensor-physics COMMAND test_hako_sensor_physics)
    set_tests_properties(hako-sensor-physics PROPERTIES TIMEOUT 30)
    add_executable(test_hako_sensor_state tests/test_hako_sensor_state.c tests/state_check.c
      board/common/src/hako_sensor_device_model.c
      board/common/src/hako_sensor_physics_module.c
      board/common/src/hako_sensor_physics_state.c
      board/common/src/hako_sensor_rotor_fault.c
      board/common/src/hako_sensor_history.c
      board/common/src/hako_sensor_registers_model.c
      board/common/src/hako_sensor_instance_model.c
      board/common/src/hako_sensor_device.c)
    target_link_libraries(test_hako_sensor_state PRIVATE Threads::Threads)
    target_compile_definitions(test_hako_sensor_state PRIVATE
      ATHRILL_DEVICE_STANDALONE_TYPES HAKO_SENSOR_DEVICE_INPROC HAKO_SENSOR_DEVICE_SNAPSHOT
      HAKO_SENSOR_DEVICE_MOTOR_STATUS)
    target_include_directories(test_hako_sensor_state PRIVATE include board/common/src board/common/include tests)
    add_test(NAME hako-sensor-state COMMAND test_hako_sensor_state)
    set_tests_properties(hako-sensor-state PROPERTIES TIMEOUT 30)
  endif()
  if(EXISTS "${HAKO_ROBOT_RUNTIME_INCLUDE_DIR}/hakoniwa/robot_runtime/embedded/state.h")
    add_executable(test_hako_runtime_state tests/test_hako_runtime_state.c board/common/src/hako_runtime_state.c)
    target_include_directories(test_hako_runtime_state PRIVATE include board/common/src tests
      "${HAKO_ROBOT_RUNTIME_INCLUDE_DIR}")
    add_test(NAME hako-runtime-state COMMAND test_hako_runtime_state)
  endif()
  add_executable(test_hako_sensor_history tests/test_hako_sensor_history.c
    board/common/src/hako_sensor_history.c)
  target_compile_definitions(test_hako_sensor_history PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_hako_sensor_history PRIVATE
    include board/common/src tests)
  add_test(NAME hako-sensor-history COMMAND test_hako_sensor_history)
  add_executable(test_sensor_period_check tests/test_sensor_period_check.c
    board/common/src/hako_sensor_period_check.c)
  target_include_directories(test_sensor_period_check PRIVATE board/common/src)
  add_test(NAME ADV-SENSOR-HOST-003.T2 COMMAND test_sensor_period_check)
  add_test(NAME ADV-SENSOR-HOST-003.T3 COMMAND test_sensor_period_check)
  add_test(NAME ADV-SENSOR-HOST-003.T4 COMMAND test_sensor_period_check)
  add_test(NAME ADV-SENSOR-HOST-005.T1 COMMAND test_sensor_period_check)
  # The sensor host's choice of implementations, with made-up ones. It needs hakoniwa-sensor-adapter
  # (its loader) and nlohmann/json.
  set(HAKONIWA_SENSOR_ADAPTER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../hakoniwa-sensor-adapter"
      CACHE PATH "hakoniwa-sensor-adapter source tree, for the sensor host's test")
  find_path(HAKO_NLOHMANN_JSON_INCLUDE_DIR nlohmann/json.hpp PATHS /usr/local/hakoniwa/include)
  if(HAKO_NLOHMANN_JSON_INCLUDE_DIR AND
     EXISTS "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp")
    enable_language(CXX)
    foreach(fake built_in one two)
      if(fake STREQUAL "built_in")
        add_library(fake_sensors_${fake} STATIC tests/fake_sensor_implementation.cpp)
      else()
        add_library(fake_sensors_${fake} MODULE tests/fake_sensor_implementation.cpp)
      endif()
      target_include_directories(fake_sensors_${fake} PRIVATE "${HAKONIWA_SENSOR_ADAPTER_DIR}/include")
      target_compile_features(fake_sensors_${fake} PRIVATE cxx_std_17)
      target_compile_definitions(fake_sensors_${fake} PRIVATE FAKE_${fake})
    endforeach()
    add_executable(test_sensor_host_implementations tests/test_sensor_host_implementations.cpp
      board/common/src/hako_sensor_host_runtime.cpp board/common/src/hako_sensor_period_check.c
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_host.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_log.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp")
    target_include_directories(test_sensor_host_implementations PRIVATE board/common/src board/common/include
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/include" "${HAKO_NLOHMANN_JSON_INCLUDE_DIR}")
    target_compile_features(test_sensor_host_implementations PRIVATE cxx_std_17)
    target_compile_definitions(test_sensor_host_implementations PRIVATE
      "HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST=HAKO_SENSOR_DEVICE_IMPLEMENTATION(built_in)")
    target_link_libraries(test_sensor_host_implementations PRIVATE fake_sensors_built_in ${CMAKE_DL_LIBS})
    foreach(number 1 2 3)
      add_test(NAME ADV-SENSOR-HOST-006.T${number} COMMAND test_sensor_host_implementations ${number}
        $<TARGET_FILE:fake_sensors_one> $<TARGET_FILE:fake_sensors_two>)
    endforeach()
    # The link to a physics, with a made-up one
    add_executable(test_physics_link tests/test_physics_link.cpp
      board/common/src/hako_sensor_device_link_physics.cpp board/common/src/hako_lidar_host.cpp
      board/common/src/hako_sensor_host_runtime.cpp board/common/src/hako_sensor_period_check.c
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_host.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/sensor_log.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/host/implementation_loader.cpp"
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/src/reference/reference_implementation.cpp")
    target_include_directories(test_physics_link PRIVATE board/common/src board/common/include
      "${HAKONIWA_SENSOR_ADAPTER_DIR}/include" "${HAKO_NLOHMANN_JSON_INCLUDE_DIR}")
    target_compile_features(test_physics_link PRIVATE cxx_std_17)
    target_compile_definitions(test_physics_link PRIVATE
      "HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST=HAKO_SENSOR_DEVICE_IMPLEMENTATION(echo)"
      HAKO_SENSOR_DEVICE_WITH_REFERENCE)
    target_link_libraries(test_physics_link PRIVATE ${CMAKE_DL_LIBS})
    foreach(number 1 2 3 4)
      add_test(NAME ADV-PHYSICS-00${number}.T1 COMMAND test_physics_link ${number})
    endforeach()
  else()
    message(STATUS "ADV-SENSOR-HOST-006 and ADV-PHYSICS are not tested: set HAKONIWA_SENSOR_ADAPTER_DIR and HAKO_NLOHMANN_JSON_INCLUDE_DIR")
  endif()
  add_executable(test_board_register_blocks tests/test_board_register_blocks.c)
  target_compile_definitions(test_board_register_blocks PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
    PIXHAWK4_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk4/pixhawk4.dtb"
    PIXHAWK6C_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6c/pixhawk6c.dtb")
  target_include_directories(test_board_register_blocks PRIVATE src/models third_party/libfdt)
  target_link_libraries(test_board_register_blocks PRIVATE athrill_device)
  add_test(NAME board-register-blocks COMMAND test_board_register_blocks)
  add_executable(test_imxrt_rom tests/test_imxrt_rom.c)
  add_test(NAME imxrt-rom COMMAND test_imxrt_rom)
  add_executable(test_imxrt1064_registers tests/test_imxrt1064_registers.c tests/state_check.c)
  target_compile_definitions(test_imxrt1064_registers PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
    MR_TROPIC_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/mr-tropic/mr-tropic.dtb")
  target_include_directories(test_imxrt1064_registers PRIVATE src/models third_party/libfdt)
  target_link_libraries(test_imxrt1064_registers PRIVATE athrill_device)
  add_test(NAME imxrt1064-registers COMMAND test_imxrt1064_registers)
  add_executable(test_stm32_dma_spec tests/test_stm32_dma_spec.c)
  target_compile_definitions(test_stm32_dma_spec PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_dma_spec PRIVATE src/models)
  target_link_libraries(test_stm32_dma_spec PRIVATE athrill_device)
  add_test(NAME stm32-dma-spec COMMAND test_stm32_dma_spec)

  add_executable(test_stm32_i2c tests/test_stm32_i2c.c)
  target_compile_definitions(test_stm32_i2c PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_i2c PRIVATE src/models)
  target_link_libraries(test_stm32_i2c PRIVATE athrill_device)
  add_test(NAME stm32-i2c COMMAND test_stm32_i2c)
  add_executable(test_i2c_reload tests/test_i2c_reload.c)
  target_compile_definitions(test_i2c_reload PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_i2c_reload PRIVATE src/models)
  target_link_libraries(test_i2c_reload PRIVATE athrill_device)
  add_test(NAME i2c-reload COMMAND test_i2c_reload)

  add_executable(test_stm32_spi tests/test_stm32_spi.c)
  target_compile_definitions(test_stm32_spi PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_spi PRIVATE src/models)
  target_link_libraries(test_stm32_spi PRIVATE athrill_device)
  add_test(NAME stm32-spi COMMAND test_stm32_spi)
  add_executable(test_h7_spi_eot tests/test_h7_spi_eot.c)
  target_compile_definitions(test_h7_spi_eot PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_h7_spi_eot PRIVATE src/models)
  target_link_libraries(test_h7_spi_eot PRIVATE athrill_device)
  add_test(NAME h7-spi-eot COMMAND test_h7_spi_eot)
  add_executable(test_h7_spi_frames tests/test_h7_spi_frames.c)
  target_compile_definitions(test_h7_spi_frames PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_h7_spi_frames PRIVATE src/models)
  target_link_libraries(test_h7_spi_frames PRIVATE athrill_device)
  add_test(NAME ADV-SPI-H7-016BIT.T1 COMMAND test_h7_spi_frames 016bit)
  add_test(NAME ADV-SPI-H7-LSBFRST.T1 COMMAND test_h7_spi_frames lsbfrst)
  # H7 SPI behaviour the model does not implement yet (RM0433 TSIZE, CFG
  # write protection, FIFO threshold, DMA requests): documented, WILL_FAIL.
  add_test(NAME stm32h7-spi-spec-gaps COMMAND test_stm32_spi spec-gaps)
  set_tests_properties(stm32h7-spi-spec-gaps PROPERTIES WILL_FAIL TRUE)

  add_executable(test_stm32_tim_dma tests/test_stm32_tim_dma.c)
  target_compile_definitions(test_stm32_tim_dma PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_tim_dma PRIVATE src/models tests)
  target_link_libraries(test_stm32_tim_dma PRIVATE athrill_device)
  add_test(NAME stm32-tim-dma COMMAND test_stm32_tim_dma)
  add_executable(test_stm32_tim tests/test_stm32_tim.c)
  target_compile_definitions(test_stm32_tim PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_tim PRIVATE src/models)
  target_link_libraries(test_stm32_tim PRIVATE athrill_device)
  add_test(NAME stm32-tim COMMAND test_stm32_tim)
  add_executable(test_chip_rates tests/test_chip_rates.c)
  target_compile_definitions(test_chip_rates PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_chip_rates PRIVATE src/models)
  target_link_libraries(test_chip_rates PRIVATE athrill_device)
  add_test(NAME chip-rates COMMAND test_chip_rates)
  add_test(NAME ADV-CHIP-ADIS16470-005.T1 COMMAND test_chip_rates)
  add_test(NAME ADV-CHIP-ICP201XX-003.T1 COMMAND test_chip_rates)
  add_executable(test_adis16470 tests/test_adis16470.c)
  target_compile_definitions(test_adis16470 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_adis16470 PRIVATE src/models tests)
  target_link_libraries(test_adis16470 PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-ADIS16470-002.T1
    COMMAND test_adis16470 protocol)
  add_test(NAME ADV-CHIP-ADIS16470-003.T1
    COMMAND test_adis16470 reset)
  add_test(NAME ADV-CHIP-ADIS16470-004.T1
    COMMAND test_adis16470 burst)
  add_test(NAME ADV-CHIP-ADIS16470-005.T2
    COMMAND test_adis16470 timing)
  add_test(NAME ADV-CHIP-ADIS16470-006.T1
    COMMAND test_adis16470 burst)
  add_test(NAME ADV-CHIP-ADIS16470-007.T1
    COMMAND test_adis16470 bandwidth)
  add_executable(test_icm45686 tests/test_icm45686.c
    board/common/src/hako_sensor_history.c)
  target_compile_definitions(test_icm45686 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_icm45686 PRIVATE src/models board/common/src tests)
  target_link_libraries(test_icm45686 PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-ICM45686-001.T1
    COMMAND test_icm45686 reset)
  add_test(NAME ADV-CHIP-ICM45686-002.T1
    COMMAND test_icm45686 configure)
  add_test(NAME ADV-CHIP-ICM45686-003.T1
    COMMAND test_icm45686 timing)
  add_test(NAME ADV-CHIP-ICM45686-003.T2
    COMMAND test_icm45686 history-interpolation)
  add_test(NAME ADV-CHIP-ICM45686-004.T1
    COMMAND test_icm45686 packet)
  add_test(NAME ADV-CHIP-ICM45686-005.T1
    COMMAND test_icm45686 flush)
  add_test(NAME ADV-CHIP-ICM45686-006.T1
    COMMAND test_icm45686 overflow)
  add_test(NAME ADV-CHIP-ICM45686-007.T1
    COMMAND test_icm45686 interrupt)
  add_test(NAME ADV-CHIP-ICM45686-008.T1
    COMMAND test_icm45686 rotation-filter)
  add_executable(test_conversion_time tests/test_conversion_time.c)
  target_compile_definitions(test_conversion_time PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_conversion_time PRIVATE src/models tests)
  target_link_libraries(test_conversion_time PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-IST8310-002.T1
    COMMAND test_conversion_time ist8310-time)
  add_test(NAME ADV-CHIP-IST8310-002.T2
    COMMAND test_conversion_time ist8310-commands)
  add_test(NAME ADV-CHIP-MS5611-002.T1
    COMMAND test_conversion_time ms5611-time)
  add_test(NAME ADV-CHIP-MS5611-003.T1
    COMMAND test_conversion_time ms5611-cold)
  add_executable(test_mount_rotation tests/test_mount_rotation.c)
  target_compile_definitions(test_mount_rotation PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_mount_rotation PRIVATE src/models tests)
  target_link_libraries(test_mount_rotation PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-MOUNT-ROTATION-001.T1
    COMMAND test_mount_rotation imu)
  add_test(NAME ADV-CHIP-MOUNT-ROTATION-001.T2
    COMMAND test_mount_rotation magnetometer)
  add_test(NAME ADV-CHIP-MOUNT-ROTATION-001.T3
    COMMAND test_mount_rotation invalid)
  add_executable(test_icp201xx tests/test_icp201xx.c)
  target_compile_definitions(test_icp201xx PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_icp201xx PRIVATE src/models tests)
  target_link_libraries(test_icp201xx PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-ICP201XX-002.T1
    COMMAND test_icp201xx startup)
  add_test(NAME ADV-CHIP-ICP201XX-004.T1
    COMMAND test_icp201xx overflow)
  add_test(NAME ADV-CHIP-ICP201XX-004.T2
    COMMAND test_icp201xx partial-flush)
  add_test(NAME ADV-CHIP-ICP201XX-005.T1
    COMMAND test_icp201xx conversion)
  add_test(NAME ADV-CHIP-ICP201XX-006.T1
    COMMAND test_icp201xx px4-30hz)
  add_test(NAME ADV-CHIP-ICP201XX-007.T1
    COMMAND test_icp201xx determinism)
  add_executable(test_bmm150 tests/test_bmm150.c)
  target_compile_definitions(test_bmm150 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_bmm150 PRIVATE src/models tests)
  target_link_libraries(test_bmm150 PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-BMM150-001.T1
    COMMAND test_bmm150 startup)
  add_test(NAME ADV-CHIP-BMM150-002.T1
    COMMAND test_bmm150 startup)
  add_test(NAME ADV-CHIP-BMM150-003.T1
    COMMAND test_bmm150 rates)
  add_test(NAME ADV-CHIP-BMM150-004.T1
    COMMAND test_bmm150 round-trip)
  add_test(NAME ADV-CHIP-BMM150-004.T2
    COMMAND test_bmm150 one-sample)
  add_test(NAME ADV-CHIP-BMM150-005.T1
    COMMAND test_bmm150 round-trip)
  add_test(NAME ADV-CHIP-BMM150-006.T1
    COMMAND test_bmm150 overflow)
  add_test(NAME ADV-CHIP-BMM150-006.T2
    COMMAND test_bmm150 no-number)
  add_executable(test_imu_fifo_history tests/test_imu_fifo_history.c)
  target_compile_definitions(test_imu_fifo_history PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_imu_fifo_history PRIVATE src/models)
  target_link_libraries(test_imu_fifo_history PRIVATE athrill_device)
  add_test(NAME ADV-SENSOR-HOST-003.T1-bmi055-accel
    COMMAND test_imu_fifo_history bmi055-accel)
  add_test(NAME ADV-SENSOR-HOST-003.T1-bmi055-gyro
    COMMAND test_imu_fifo_history bmi055-gyro)
  add_test(NAME ADV-SENSOR-HOST-003.T1-icm42688p
    COMMAND test_imu_fifo_history icm42688p)
  add_test(NAME ADV-CHIP-ICM42688-005.T1
    COMMAND test_imu_fifo_history icm42688p count)
  add_test(NAME ADV-CHIP-IIM42652-001.T1
    COMMAND test_imu_fifo_history identity)
  add_test(NAME ADV-SENSOR-HOST-003.T1-icm20689
    COMMAND test_imu_fifo_history icm20689)
  add_test(NAME ADV-FIFO-008.T1-bmi055-accel
    COMMAND test_imu_fifo_history bmi055-accel retime)
  add_test(NAME ADV-FIFO-008.T1-bmi055-gyro
    COMMAND test_imu_fifo_history bmi055-gyro retime)
  add_test(NAME ADV-FIFO-008.T1-icm42688p
    COMMAND test_imu_fifo_history icm42688p retime)
  add_test(NAME ADV-FIFO-008.T1-icm20689
    COMMAND test_imu_fifo_history icm20689 retime)
  add_executable(test_imu_filters tests/test_imu_filters.c)
  target_compile_definitions(test_imu_filters PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_imu_filters PRIVATE src/models)
  target_link_libraries(test_imu_filters PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-BMI055A-003.T1
    COMMAND test_imu_filters bmi055-accel-pmu-bw)
  add_test(NAME ADV-CHIP-BMI055G-003.T1
    COMMAND test_imu_filters bmi055-gyro-bw)
  add_test(NAME ADV-CHIP-ICM42688-004.T1-gyro-ui
    COMMAND test_imu_filters icm42688-gyro-ui)
  add_test(NAME ADV-CHIP-ICM42688-004.T1-accel-ui
    COMMAND test_imu_filters icm42688-accel-ui)
  add_test(NAME ADV-CHIP-ICM42688-004.T1-gyro-aaf
    COMMAND test_imu_filters icm42688-gyro-aaf)
  add_test(NAME ADV-CHIP-ICM42688-004.T1-accel-aaf
    COMMAND test_imu_filters icm42688-accel-aaf)
  add_test(NAME ADV-CHIP-ICM20689-003.T1-gyro
    COMMAND test_imu_filters icm20689-gyro-dlpf)
  add_test(NAME ADV-CHIP-ICM20689-003.T1-accel
    COMMAND test_imu_filters icm20689-accel-dlpf)
  add_test(NAME ADV-IMU-FILTER-001.T1
    COMMAND test_imu_filters icm42688-gyro-ui)
  add_test(NAME ADV-IMU-FILTER-002.T1
    COMMAND test_imu_filters icm42688-gyro-ui)
  add_test(NAME ADV-IMU-FILTER-002.T2
    COMMAND test_imu_filters icm42688-accel-ui)
  add_executable(test_fm25v02 tests/test_fm25v02.c)
  target_compile_definitions(test_fm25v02 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_fm25v02 PRIVATE src/models)
  target_link_libraries(test_fm25v02 PRIVATE athrill_device)
  add_test(NAME fm25v02 COMMAND test_fm25v02)
  add_executable(test_eeprom_24lc64 tests/test_eeprom_24lc64.c)
  target_compile_definitions(test_eeprom_24lc64 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_eeprom_24lc64 PRIVATE src/models tests)
  target_link_libraries(test_eeprom_24lc64 PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-24LC64-002.T1
    COMMAND test_eeprom_24lc64 byte-write)
  add_test(NAME ADV-CHIP-24LC64-002.T2
    COMMAND test_eeprom_24lc64 upper-bits)
  add_test(NAME ADV-CHIP-24LC64-003.T1
    COMMAND test_eeprom_24lc64 page-wrap)
  add_test(NAME ADV-CHIP-24LC64-003.T2
    COMMAND test_eeprom_24lc64 page-overwrite)
  add_test(NAME ADV-CHIP-24LC64-004.T1
    COMMAND test_eeprom_24lc64 read-wrap)
  add_test(NAME ADV-CHIP-24LC64-004.T2
    COMMAND test_eeprom_24lc64 current-address)
  add_test(NAME ADV-CHIP-24LC64-005.T1
    COMMAND test_eeprom_24lc64 busy)
  add_test(NAME ADV-CHIP-24LC64-005.T2
    COMMAND test_eeprom_24lc64 address-only)
  add_test(NAME ADV-CHIP-24LC64-005.T3
    COMMAND test_eeprom_24lc64 repeated-start)
  add_test(NAME ADV-CHIP-24LC64-006.T1
    COMMAND test_eeprom_24lc64 persistence)
  add_test(NAME ADV-CHIP-24LC64-006.T2
    COMMAND test_eeprom_24lc64 two-files)
  add_test(NAME ADV-CHIP-24LC64-006.T3
    COMMAND test_eeprom_24lc64 invalid-file)
  add_test(NAME ADV-CHIP-24LC64-007.T1
    COMMAND test_eeprom_24lc64 stm32)
  add_executable(test_ina228 tests/test_ina228.c)
  target_compile_definitions(test_ina228 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_ina228 PRIVATE src/models tests)
  target_link_libraries(test_ina228 PRIVATE athrill_device)
  add_test(NAME ADV-CHIP-INA228-001.T1
    COMMAND test_ina228 reset-values)
  add_test(NAME ADV-CHIP-INA228-001.T2
    COMMAND test_ina228 pointer)
  add_test(NAME ADV-CHIP-INA228-001.T3
    COMMAND test_ina228 writes)
  add_test(NAME ADV-CHIP-INA228-002.T1
    COMMAND test_ina228 table-8-4)
  add_test(NAME ADV-CHIP-INA228-002.T2
    COMMAND test_ina228 signed-range)
  add_test(NAME ADV-CHIP-INA228-002.T3
    COMMAND test_ina228 limits)
  add_test(NAME ADV-CHIP-INA228-003.T1
    COMMAND test_ina228 cycle-timing)
  add_test(NAME ADV-CHIP-INA228-003.T2
    COMMAND test_ina228 conversion-ready)
  add_test(NAME ADV-CHIP-INA228-003.T3
    COMMAND test_ina228 triggered)
  add_test(NAME ADV-CHIP-INA228-003.T4
    COMMAND test_ina228 enabled-inputs)
  add_test(NAME ADV-CHIP-INA228-003.T5
    COMMAND test_ina228 delay-reset)
  add_test(NAME ADV-CHIP-INA228-003.T6
    COMMAND test_ina228 settings)
  add_test(NAME ADV-CHIP-INA228-004.T1
    COMMAND test_ina228 motors)
  add_test(NAME ADV-CHIP-INA228-004.T2
    COMMAND test_ina228 fixed-fallback)
  add_test(NAME ADV-CHIP-INA228-004.T3
    COMMAND test_ina228 properties)
  add_test(NAME ADV-CHIP-INA228-005.T1
    COMMAND test_ina228 stm32)
  add_executable(test_gpio_high tests/test_gpio_high.c)
  target_compile_definitions(test_gpio_high PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_gpio_high PRIVATE src/models tests)
  target_link_libraries(test_gpio_high PRIVATE athrill_device)
  add_test(NAME ADV-GPIO-003.T1
    COMMAND test_gpio_high held)
  add_test(NAME ADV-GPIO-003.T2
    COMMAND test_gpio_high refused)

  add_executable(test_stm32_adc tests/test_stm32_adc.c)
  target_compile_definitions(test_stm32_adc PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_adc PRIVATE src/models tests)
  target_link_libraries(test_stm32_adc PRIVATE athrill_device)
  add_test(NAME ADV-ADC-001.T1
    COMMAND test_stm32_adc h7-registers)
  add_test(NAME ADV-ADC-001.T2
    COMMAND test_stm32_adc f7-registers)
  add_test(NAME ADV-ADC-001.T3
    COMMAND test_stm32_adc h7-control)
  add_test(NAME ADV-ADC-001.T4
    COMMAND test_stm32_adc f7-control)
  add_test(NAME ADV-ADC-002.T1
    COMMAND test_stm32_adc h7-flags)
  add_test(NAME ADV-ADC-002.T2
    COMMAND test_stm32_adc f7-flags)
  add_test(NAME ADV-ADC-002.T3
    COMMAND test_stm32_adc common-status)
  add_test(NAME ADV-ADC-002.T4
    COMMAND test_stm32_adc modes)
  add_test(NAME ADV-ADC-003.T1
    COMMAND test_stm32_adc h7-resolution)
  add_test(NAME ADV-ADC-003.T2
    COMMAND test_stm32_adc f7-resolution)
  add_test(NAME ADV-ADC-003.T3
    COMMAND test_stm32_adc limits)
  add_test(NAME ADV-ADC-004.T1
    COMMAND test_stm32_adc motors)
  add_test(NAME ADV-ADC-004.T2
    COMMAND test_stm32_adc fixed-fallback)
  add_test(NAME ADV-ADC-004.T3
    COMMAND test_stm32_adc properties)
  add_test(NAME ADV-ADC-005.T1
    COMMAND test_stm32_adc px4-h7)
  add_test(NAME ADV-ADC-005.T2
    COMMAND test_stm32_adc px4-f7)
  add_executable(test_ublox tests/test_ublox.c)
  target_compile_definitions(test_ublox PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_ublox PRIVATE src/models)
  target_link_libraries(test_ublox PRIVATE athrill_device)
  add_test(NAME ublox COMMAND test_ublox)

  add_executable(test_scenario tests/test_scenario.c)
  target_compile_definitions(test_scenario PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_scenario PRIVATE src/models)
  target_link_libraries(test_scenario PRIVATE athrill_device)
  add_test(NAME scenario COMMAND test_scenario WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})

  add_executable(test_crsf_receiver tests/test_crsf_receiver.c)
  target_compile_definitions(test_crsf_receiver PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_crsf_receiver PRIVATE src/models)
  target_link_libraries(test_crsf_receiver PRIVATE athrill_device)
  add_test(NAME crsf-receiver COMMAND test_crsf_receiver WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
  add_executable(test_mavlink_scenario tests/test_mavlink_scenario.c)
  target_compile_definitions(test_mavlink_scenario PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_mavlink_scenario PRIVATE src/models)
  target_link_libraries(test_mavlink_scenario PRIVATE athrill_device)
  add_test(NAME mavlink-scenario COMMAND test_mavlink_scenario WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
  add_executable(test_dshot_esc tests/test_dshot_esc.c)
  target_compile_definitions(test_dshot_esc PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_dshot_esc PRIVATE src/models tests)
  target_link_libraries(test_dshot_esc PRIVATE athrill_device)
  add_test(NAME dshot-esc COMMAND test_dshot_esc)
  add_executable(test_stm32_tim_dma_burst tests/test_stm32_tim_dma_burst.c)
  target_compile_definitions(test_stm32_tim_dma_burst PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_tim_dma_burst PRIVATE src/models tests)
  target_link_libraries(test_stm32_tim_dma_burst PRIVATE athrill_device)
  add_test(NAME stm32-tim-dma-burst COMMAND test_stm32_tim_dma_burst)

  add_executable(test_stm32_uart tests/test_stm32_uart.c)
  target_compile_definitions(test_stm32_uart PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_uart PRIVATE src/models)
  target_link_libraries(test_stm32_uart PRIVATE athrill_device)
  add_test(NAME stm32-uart COMMAND test_stm32_uart)
  add_test(NAME stm32-uart-spec-gaps COMMAND test_stm32_uart spec-gaps)
  set_tests_properties(stm32-uart-spec-gaps PROPERTIES WILL_FAIL TRUE)

  add_executable(test_stm32_uart_link tests/test_stm32_uart_link.c)
  target_include_directories(test_stm32_uart_link PRIVATE src/models)
  target_link_libraries(test_stm32_uart_link PRIVATE athrill_device)
  add_test(NAME stm32-uart-link COMMAND test_stm32_uart_link
    "${CMAKE_CURRENT_SOURCE_DIR}/docs/configuration.md")

  add_executable(test_stm32_uart_udp tests/test_stm32_uart_udp.c)
  target_compile_definitions(test_stm32_uart_udp PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_stm32_uart_udp PRIVATE src/models src/net)
  target_link_libraries(test_stm32_uart_udp PRIVATE athrill_device Threads::Threads)
  if(WIN32)
    target_include_directories(test_stm32_uart_udp BEFORE PRIVATE compat/windows)
  endif()
  add_test(NAME stm32-uart-udp COMMAND test_stm32_uart_udp)

  add_library(test_tick_skip_plugin MODULE tests/test_tick_skip_plugin.c)
  target_compile_definitions(test_tick_skip_plugin PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_tick_skip_plugin PRIVATE include)
  set_target_properties(test_tick_skip_plugin PROPERTIES PREFIX "")
  add_executable(test_tick_skip tests/test_tick_skip.c)
  target_compile_definitions(test_tick_skip PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  if(ATHRILL_DEVICE_ENABLE_TICK_SKIP)
    target_compile_definitions(test_tick_skip PRIVATE TEST_TICK_SKIP_COMPILED)
  endif()
  target_include_directories(test_tick_skip PRIVATE tests)
  target_link_libraries(test_tick_skip PRIVATE athrill_device)
  add_dependencies(test_tick_skip generate-test-dtbs)
  add_test(NAME tick-skip-directed COMMAND test_tick_skip directed)
  add_test(NAME tick-skip-random COMMAND test_tick_skip random)
  add_test(NAME tick-skip-pwm COMMAND test_tick_skip pwm)
  add_test(NAME tick-skip-dshot COMMAND test_tick_skip dshot)
  add_test(NAME stm32-uart-console-input COMMAND test_tick_skip console-input)
  add_test(NAME tick-skip-contract
    COMMAND test_tick_skip contract $<TARGET_FILE:test_tick_skip_plugin>)
  add_executable(test_tick_skip_board tests/test_tick_skip_board.c)
  target_compile_definitions(test_tick_skip_board PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES
    PIXHAWK4_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk4/pixhawk4.dtb")
  target_include_directories(test_tick_skip_board PRIVATE tests)
  target_link_libraries(test_tick_skip_board PRIVATE athrill_device)
  add_test(NAME tick-skip-board COMMAND test_tick_skip_board)

  add_library(test_esc_fault_plugin MODULE tests/test_esc_fault_plugin.c)
  target_compile_definitions(test_esc_fault_plugin PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_esc_fault_plugin PRIVATE include)
  set_target_properties(test_esc_fault_plugin PROPERTIES PREFIX "")
  add_executable(test_esc_fault tests/test_esc_fault.c)
  target_compile_definitions(test_esc_fault PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_include_directories(test_esc_fault PRIVATE tests)
  target_link_libraries(test_esc_fault PRIVATE athrill_device)
  add_dependencies(test_esc_fault generate-test-dtbs test_esc_fault_plugin)
  add_test(NAME esc-fault
    COMMAND test_esc_fault $<TARGET_FILE:test_esc_fault_plugin>)

  add_executable(test_channel tests/test_channel.c)
  target_compile_definitions(test_channel PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_channel PRIVATE athrill_device)
  add_executable(test_channel_state tests/test_channel_state.c tests/state_check.c)
  target_compile_definitions(test_channel_state PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_channel_state PRIVATE athrill_device)

  add_executable(test_spi_protocol tests/test_spi_protocol.c)
  target_compile_definitions(test_spi_protocol PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_spi_protocol PRIVATE athrill_device)

  add_executable(test_i2c_protocol tests/test_i2c_protocol.c)
  target_compile_definitions(test_i2c_protocol PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_i2c_protocol PRIVATE athrill_device)

  add_executable(test_uart_protocol tests/test_uart_protocol.c)
  target_compile_definitions(test_uart_protocol PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_uart_protocol PRIVATE athrill_device)

  add_executable(test_dma_protocol tests/test_dma_protocol.c)
  target_compile_definitions(test_dma_protocol PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_dma_protocol PRIVATE athrill_device)

  add_executable(test_sd_protocol tests/test_sd_protocol.c)
  target_compile_definitions(test_sd_protocol PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES)
  target_link_libraries(test_sd_protocol PRIVATE athrill_device)

  add_executable(test_pixhawk4_dtb tests/test_pixhawk4_dtb.c
    third_party/libfdt/libfdt.c)
  target_include_directories(test_pixhawk4_dtb PRIVATE third_party/libfdt)
  target_compile_definitions(test_pixhawk4_dtb PRIVATE
    PIXHAWK4_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk4/pixhawk4.dtb"
    PIXHAWK4_HAKONIWA_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk4/pixhawk4-hakoniwa.dtb"
    PIXHAWK4_HAKONIWA_DSHOT_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk4/pixhawk4-hakoniwa-dshot.dtb"
    PIXHAWK4_HAKONIWA_DSHOT_SENSORS_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk4/pixhawk4-hakoniwa-dshot-sensors.dtb")

  add_executable(test_pixhawk6c_dtb tests/test_pixhawk6c_dtb.c
    third_party/libfdt/libfdt.c)
  target_include_directories(test_pixhawk6c_dtb PRIVATE third_party/libfdt)
  target_compile_definitions(test_pixhawk6c_dtb PRIVATE
    PIXHAWK6C_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6c/pixhawk6c.dtb"
    PIXHAWK6C_HAKONIWA_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6c/pixhawk6c-hakoniwa.dtb"
    PIXHAWK6C_HAKONIWA_DSHOT_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6c/pixhawk6c-hakoniwa-dshot.dtb")

  add_executable(test_mr_tropic_dtb tests/test_mr_tropic_dtb.c third_party/libfdt/libfdt.c)
  target_include_directories(test_mr_tropic_dtb PRIVATE third_party/libfdt)
  target_compile_definitions(test_mr_tropic_dtb PRIVATE
    MR_TROPIC_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/mr-tropic/mr-tropic.dtb"
    MR_TROPIC_HAKONIWA_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/mr-tropic/mr-tropic-hakoniwa.dtb")

  add_executable(test_pixhawk6x_dtb tests/test_pixhawk6x_dtb.c
    third_party/libfdt/libfdt.c)
  target_include_directories(test_pixhawk6x_dtb PRIVATE third_party/libfdt)
  target_compile_definitions(test_pixhawk6x_dtb PRIVATE
    PIXHAWK6X_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x.dtb"
    PIXHAWK6X_HAKONIWA_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-hakoniwa.dtb"
    PIXHAWK6X_HAKONIWA_DSHOT_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-hakoniwa-dshot.dtb"
    PIXHAWK6X_HAKONIWA_DSHOT_SENSORS_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-hakoniwa-dshot-sensors.dtb"
    PIXHAWK6X_REV6_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev6.dtb"
    PIXHAWK6X_REV6_HAKONIWA_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev6-hakoniwa.dtb"
    PIXHAWK6X_REV6_HAKONIWA_DSHOT_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev6-hakoniwa-dshot.dtb"
    PIXHAWK6X_REV6_HAKONIWA_DSHOT_SENSORS_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev6-hakoniwa-dshot-sensors.dtb"
    PIXHAWK6X_REV6_HAKONIWA_DSHOT_SENSORS_LITE_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev6-hakoniwa-dshot-sensors-lite.dtb"
    PIXHAWK6X_REV8_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev8.dtb"
    PIXHAWK6X_REV8_HAKONIWA_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev8-hakoniwa.dtb"
    PIXHAWK6X_REV8_HAKONIWA_DSHOT_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev8-hakoniwa-dshot.dtb"
    PIXHAWK6X_REV8_HAKONIWA_DSHOT_SENSORS_DTB="${CMAKE_CURRENT_SOURCE_DIR}/boards/pixhawk6x/pixhawk6x-rev8-hakoniwa-dshot-sensors.dtb")

  add_library(test_plugin_good MODULE tests/test_plugin.c)
  target_compile_definitions(test_plugin_good PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_plugin_good PRIVATE include)
  set_target_properties(test_plugin_good PROPERTIES PREFIX "")

  add_library(test_plugin_bad MODULE tests/test_plugin.c)
  target_compile_definitions(test_plugin_bad PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_PLUGIN_BAD_ABI)
  target_include_directories(test_plugin_bad PRIVATE include)
  set_target_properties(test_plugin_bad PROPERTIES PREFIX "")

  add_library(test_plugin_old_minor MODULE tests/test_plugin.c)
  target_compile_definitions(test_plugin_old_minor PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_PLUGIN_OLD_MINOR)
  target_include_directories(test_plugin_old_minor PRIVATE include)
  set_target_properties(test_plugin_old_minor PROPERTIES PREFIX "")

  add_library(test_plugin_135 MODULE tests/test_plugin.c)
  target_compile_definitions(test_plugin_135 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES TEST_PLUGIN_135)
  target_include_directories(test_plugin_135 PRIVATE include)
  set_target_properties(test_plugin_135 PROPERTIES PREFIX "")

  add_library(test_plugin_137 MODULE tests/test_plugin.c)
  target_compile_definitions(test_plugin_137 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES TEST_PLUGIN_137)
  target_include_directories(test_plugin_137 PRIVATE include)
  set_target_properties(test_plugin_137 PROPERTIES PREFIX "")

  add_library(test_plugin_138 MODULE tests/test_plugin.c)
  target_compile_definitions(test_plugin_138 PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES TEST_PLUGIN_138)
  target_include_directories(test_plugin_138 PRIVATE include)
  set_target_properties(test_plugin_138 PROPERTIES PREFIX "")

  add_library(test_plugin_dma MODULE tests/test_plugin_dma.c)
  target_compile_definitions(test_plugin_dma PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_plugin_dma PRIVATE include)
  set_target_properties(test_plugin_dma PROPERTIES PREFIX "")
  add_executable(test_dma_request tests/test_dma_request.c)
  target_compile_definitions(test_dma_request PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_link_libraries(test_dma_request PRIVATE athrill_device)
  add_dependencies(test_dma_request generate-test-dtbs test_plugin_dma)
  add_test(NAME dma-request-lines
    COMMAND test_dma_request $<TARGET_FILE:test_plugin_dma>)

  add_library(test_plugin_range_scan MODULE tests/test_plugin_range_scan.c)
  target_compile_definitions(test_plugin_range_scan PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(test_plugin_range_scan PRIVATE include)
  set_target_properties(test_plugin_range_scan PROPERTIES PREFIX "")
  add_executable(test_range_scan tests/test_range_scan.c)
  target_compile_definitions(test_range_scan PRIVATE
    ATHRILL_DEVICE_STANDALONE_TYPES TEST_DTB_DIR="${TEST_DTB_DIR}")
  target_link_libraries(test_range_scan PRIVATE athrill_device)
  add_dependencies(test_range_scan generate-test-dtbs)
  add_test(NAME range-scan
    COMMAND test_range_scan $<TARGET_FILE:test_plugin_range_scan>)

  add_test(NAME rp1-gpio-runtime COMMAND test_device_tree rp1-gpio)
  add_test(NAME rp1-pwm-runtime COMMAND test_device_tree rp1-pwm)
  add_test(NAME rp1-gem-runtime COMMAND test_device_tree rp1-gem)
  add_test(NAME rp1-ssi-dma-runtime COMMAND test_device_tree rp1-ssi-dma)
  add_test(NAME dw-i2c-runtime COMMAND test_device_tree dw-i2c)
  add_test(NAME dw-ssi-runtime COMMAND test_device_tree dw-ssi)
  add_test(NAME device-tree-framework
    COMMAND test_device_tree $<TARGET_FILE:test_plugin_good> $<TARGET_FILE:test_plugin_bad>
      $<TARGET_FILE:test_plugin_old_minor> $<TARGET_FILE:test_plugin_135> $<TARGET_FILE:test_plugin_137>
      $<TARGET_FILE:test_plugin_138>)
  add_test(NAME channel-engine COMMAND test_channel)
  add_test(NAME channel-state COMMAND test_channel_state)
  add_test(NAME protocol-spi COMMAND test_spi_protocol)
  add_test(NAME protocol-i2c COMMAND test_i2c_protocol)
  add_test(NAME protocol-uart COMMAND test_uart_protocol)
  add_test(NAME protocol-dma COMMAND test_dma_protocol)
  add_test(NAME protocol-sd COMMAND test_sd_protocol)
  add_test(NAME pixhawk4-dtb COMMAND test_pixhawk4_dtb)
  add_test(NAME pixhawk6c-dtb COMMAND test_pixhawk6c_dtb)
  add_test(NAME mr-tropic-dtb COMMAND test_mr_tropic_dtb)
  add_test(NAME pixhawk6x-dtb COMMAND test_pixhawk6x_dtb)
endif()

if(ATHRILL_DEVICE_YAML_SOURCE_DIR)
  install(TARGETS athrill_device_yaml EXPORT athrill-device-targets ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
endif()
install(TARGETS athrill_device EXPORT athrill-device-targets
  ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}")
install(FILES include/athrill_aintc.h include/athrill_device_if.h include/athrill_channel.h
  include/athrill_esp32c3_intmtx.h
  include/athrill_esp32s3_intmtx.h
  include/athrill_esp32s3_core1.h
  include/athrill_state.h
  include/athrill_protocol_spi.h
  include/athrill_protocol_i2c.h
  include/athrill_protocol_sd.h
  include/athrill_protocol_pci.h
  include/athrill_protocol_uart.h
  include/athrill_protocol_dma.h
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(EXPORT athrill-device-targets NAMESPACE athrill-device::
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/athrill-device")
