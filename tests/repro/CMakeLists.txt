# repro(<file> <case>...): each case is a process and a test of its own. WRAP: functions of the linker's --wrap
function(repro name)
  cmake_parse_arguments(R "" "" "CASES;WRAP;LIBS" ${ARGN})
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${name}.cpp)
    add_executable(${name} ${name}.cpp)
    target_compile_features(${name} PRIVATE cxx_std_17)
  else()
    add_executable(${name} ${name}.c)
  endif()
  target_compile_definitions(${name} PRIVATE ATHRILL_DEVICE_STANDALONE_TYPES)
  target_include_directories(${name} PRIVATE ../../src/models ../../src/net ../../src .. .)
  target_link_libraries(${name} PRIVATE athrill_device ${R_LIBS})
  foreach(function ${R_WRAP})
    target_link_options(${name} PRIVATE -Wl,--wrap=${function})
  endforeach()
  foreach(case ${R_CASES})
    add_test(NAME ${name}-${case} COMMAND ${name} ${case})
    set_tests_properties(${name}-${case} PROPERTIES TIMEOUT 30 LABELS repro)
  endforeach()
endfunction()

repro(repro_296_sdhost WRAP calloc
  CASES dma-ring sdhost-hbct-0 sdhost-4gib sdhost-hblc-0 sdhost-no-memory dma-2d-again dma-enable)
repro(repro_296_sdhci CASES command-in-transfer no-card unknown-command-sdio)

repro(repro_298_net CASES num-0-transmit num-0-receive num-huge-ring tcp-stops frame-too-long)
repro(repro_298_block CASES partial-write)
repro(repro_298_emmc2 CASES auto-error-stays)

repro(repro_297_w5500 LIBS Threads::Threads CASES tcp-stops no-link too-long client-gone size-3k viewer-says-nothing)
repro(repro_297_can LIBS ${CMAKE_DL_LIBS} CASES full-queue)
target_compile_definitions(repro_297_can PRIVATE BUS_MODULE="$<TARGET_FILE:athrill_device_bus>")
add_dependencies(repro_297_can athrill_device_bus)

repro(repro_295_pl011 CASES rts-null tx-interrupt)
repro(repro_295_terminal CASES taken-at-reset)
repro(repro_295_gpio CASES level-event pins-above-53)
repro(repro_295_runtime CASES output-then-input high-at-reset aux-node-first pl011-node-first)
target_compile_definitions(repro_295_runtime PRIVATE REPRO_DTB_DIR="${CMAKE_CURRENT_BINARY_DIR}")
add_custom_target(repro-dtbs COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/make_repro_dtbs.py ${CMAKE_CURRENT_BINARY_DIR})
add_dependencies(repro_295_runtime repro-dtbs)
repro(repro_295_pm CASES time-left)

repro(repro_285_bxcan CASES reset-cancelled reset-on-line)
repro(repro_285_fdcan CASES late-delivery esi-length nbtp-without-cce tscc-without-cce ram-failure cancel-then-init)

repro(repro_281_dma CASES service-limit over-32-bits cr-while-enabled tcie-later memory-to-memory two-requesters packed-bytes)
repro(repro_281_dmamux CASES csr-written before-the-dma two-requesters)
repro(repro_281_sdmmc CASES f7-dten-in-write f7-cmd13-in-data h7-cmd13-in-data f7-second-command f7-less-dlen
  f7-done-refused h7-done-refused f7-byte-of-fifo h7-idma-failed h7-base-changed h7-idmaen-again)

repro(repro_283_i2c CASES start-only dma-request nbytes-after-tcr long-message)
repro(repro_283_spi CASES f7-interrupt h7-interrupt f7-overrun h7-overrun f7-lsbfirst h7-threshold cs-low-at-reset two-chips)
repro(repro_283_fram WRAP pwrite CASES protected write-failed longer-file first-byte-00)
repro(repro_283_eeprom WRAP pwrite64 CASES write-failed)
repro(repro_283_gpio WRAP athrill_device_exti_fabrics CASES h7-moder imr-later two-lines)
repro(repro_283_adc CASES eoc-interrupt dma continuous)

repro(repro_284_imu CASES period-0-icm20689 period-0-icm42688p period-0-bmi055
  no-history-icm20689 no-history-icm42688p no-history-bmi055)

repro(repro_282_tim CASES down-from-0 ug-with-udis center-ends watcher-only)
repro(repro_282_uart CASES closed-port dma-together ovrdis-fifo port-taken)
repro(repro_282_motor CASES consumption nine-motors nine-stops equal-bits sample-failed refused)
repro(repro_282_gps CASES date sync-twice full-queue)
repro(repro_282_rc CASES full-queue)
