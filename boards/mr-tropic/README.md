# NXP MR-Tropic

An i.MX RT1064 (`../nxp-imxrt`) with the console on LPUART6, 57600 baud. An unmodified PX4 v1.18.0 (`nxp_mr-tropic`)
starts to `nsh>` and keeps its settings over a restart. **It does not fly yet**: SPI, I2C and the sensors are missing.

## Run PX4

```sh
boards/mr-tropic/make-elf.sh nxp_mr-tropic_default.bin px4.elf
cat > config.txt <<'C'
DEVICE_CPU_FREQ 576
DEBUG_FUNC_ENABLE_SKIP_CLOCK 1
DEVICE_CONFIG_STM32_BOOT_ADDR 0x70022000
DISABLE_SYMBOL_UNDERSCORE 1
DEVICE_CONFIG_DEVICE_TICK_SKIP 1
DEVICE_CONFIG_DEVICE_TREE boards/mr-tropic/mr-tropic.dtb
DEVICE_CONFIG_STM32_JIT 1
C
athrill3 -c1 -m boards/mr-tropic/memory.txt -d config.txt -t 57600000000 px4.elf
```

`athrill3` is that of [athrill-target-stm32](https://github.com/hakoniwalab/athrill-target-stm32), for its Cortex-M7.
Without a boot loader, the run starts from the vectors of PX4 at `0x70022000`.

`memory.txt` has the sizes that PX4 chooses: 384 KB at 0, 128 KB at `0x20000000` and 512 KB at `0x20200000`. The last
256 KB of the flash can be written, for the settings. The first start writes the network settings and restarts once. The
flash starts empty in each run.
