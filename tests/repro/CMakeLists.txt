# repro(<file> <case>...): each case is a process and a test of its own. WRAP: functions of the linker's --wrap
function(repro name)
  cmake_parse_arguments(R "" "" "CASES;WRAP;LIBS" ${ARGN})
  add_executable(${name} ${name}.c)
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
