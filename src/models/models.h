/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_MODELS_H
#define ATHRILL_DEVICE_MODELS_H

#include "athrill_device_if.h"

#include <stddef.h>

struct UartTcp;
struct UartUdp;
typedef struct AthrillDeviceUartLinks {
	struct UartTcp *tcp[8];
	struct UartUdp *udp[8];
} AthrillDeviceUartLinks;
AthrillDeviceUartLinks *athrill_device_uart_links(const AthrillDeviceNode *node);

struct Stm32ExtiFabric;
struct Stm32ExtiFabric **athrill_device_exti_fabrics(const AthrillDeviceNode *node);
sint32 athrill_device_gpio_follow_output(const AthrillDeviceNode *node, AthrillDeviceGpioLine line,
	AthrillDeviceGpioEdge callback, void *instance);

extern const AthrillDeviceModelOps athrill_device_fm25v02_model;
extern const AthrillDeviceModelOps athrill_device_eeprom_24lc64_model;
extern const AthrillDeviceModelOps athrill_device_ina228_model;
extern const AthrillDeviceModelOps athrill_device_bmi055_model;
extern const AthrillDeviceModelOps athrill_device_bosch_bmi088_accel_model;
extern const AthrillDeviceModelOps athrill_device_bosch_bmi088_gyro_model;
extern const AthrillDeviceModelOps athrill_device_adis16470_model;
extern const AthrillDeviceModelOps athrill_device_icp201xx_model;
extern const AthrillDeviceModelOps athrill_device_ms5611_model;
extern const AthrillDeviceModelOps athrill_device_bosch_bmp388_model;
extern const AthrillDeviceModelOps athrill_device_ist8310_model;
extern const AthrillDeviceModelOps athrill_device_bmm150_model;
extern const AthrillDeviceModelOps athrill_device_ublox_m8_model;
extern const AthrillDeviceModelOps athrill_device_crsf_receiver_model;
extern const AthrillDeviceModelOps athrill_device_mavlink_scenario_model;
/* MAVLink helpers (mavlink_scenario.c), exposed for tests */
uint16 athrill_mavlink_crc(uint16 crc, uint8 data);
uint32 athrill_mavlink_frame(uint8 sequence, uint8 system_id, uint8 component_id, uint32 message_id,
	uint8 crc_extra, const uint8 *payload, uint32 length, uint8 *frame);
uint32 athrill_mavlink_heartbeat(uint8 *payload);
uint32 athrill_mavlink_position_target(uint32 time_boot_ms, float32 x, float32 y, float32 z, float32 yaw,
	uint8 target_system, uint8 target_component, uint8 *payload);
uint32 athrill_mavlink_command_long(uint16 command, const float32 param[7], uint8 target_system,
	uint8 target_component, uint8 *payload);
uint64 athrill_mavlink_scenario_frames(void *instance, uint32 kind);
/* CRSF helpers (crsf_receiver.c), exposed for tests */
uint8 athrill_crsf_crc8(uint8 crc, uint8 data);
uint32 athrill_crsf_value(double us);
void athrill_crsf_frame(const uint32 values[16], uint8 *frame);
extern const AthrillDeviceModelOps athrill_device_icm20689_model;
extern const AthrillDeviceModelOps athrill_device_icm42688p_model;
extern const AthrillDeviceModelOps athrill_device_icm45686_model;
extern const AthrillDeviceModelOps athrill_device_iim42652_model;
extern const AthrillDeviceModelOps athrill_device_stm32_gpio_model;
extern const AthrillDeviceModelOps athrill_device_stm32_exti_model;
extern const AthrillDeviceModelOps athrill_device_stm32_syscfg_model;
extern const AthrillDeviceModelOps athrill_device_stm32_dmamux_model;
extern const AthrillDeviceModelOps athrill_device_stm32_dma_model;
extern const AthrillDeviceModelOps athrill_device_stm32_sdmmc_model;
extern const AthrillDeviceModelOps athrill_device_sdcard_model;
extern const AthrillDeviceModelOps athrill_device_register_block_model;
extern const AthrillDeviceModelOps athrill_device_am1808_timer_model;
extern const AthrillDeviceModelOps athrill_device_am1808_uart_model;
extern const AthrillDeviceModelOps athrill_device_am1808_gpio_model;
sint32 am1808_gpio_watch(void *instance, uint32 pin,
	void (*changed)(void *, std_bool, std_bool), void *listener);
extern const AthrillDeviceModelOps athrill_device_am1808_control_model;
extern const AthrillDeviceModelOps athrill_device_am1808_ehrpwm_model;
extern const AthrillDeviceModelOps athrill_device_am1808_ecap_model;
int am1808_pwm_bind(void *instance, void *syscfg);
extern const AthrillDeviceModelOps athrill_device_am1808_edma_model;
extern const AthrillDeviceModelOps athrill_device_am1808_pruss_model;
extern const AthrillDeviceModelOps athrill_device_am1808_mcasp_model;
extern const AthrillDeviceModelOps athrill_device_am1808_spi_model;
extern const AthrillDeviceModelOps athrill_device_am1808_mmc_model;
extern const AthrillDeviceModelOps athrill_device_st7586s_model;
void st7586s_finish(void *instance);
extern const AthrillDeviceModelOps athrill_device_riscv_mtimer_model;
extern const AthrillDeviceModelOps athrill_device_test_watchdog_model;
extern const AthrillDeviceModelOps athrill_device_stm32_iwdg_model;
extern const AthrillDeviceModelOps athrill_device_stm32_bxcan_model;
extern const AthrillDeviceModelOps athrill_device_stm32_fdcan_model;
extern const AthrillDeviceModelOps athrill_device_shakti_uart_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_uart_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_flash_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_flash_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_sha_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_sha_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_systimer_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_timg_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_rtc_cntl_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_rtc_cntl_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_system_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_system_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_gpio_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_spi_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_gdma_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_gpio_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_spi_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_gdma_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_saradc_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_sens_adc_model;
extern const AthrillDeviceModelOps athrill_device_esp32c3_ledc_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_ledc_model;
extern const AthrillDeviceModelOps athrill_device_esp32_i2c_model;
extern const AthrillDeviceModelOps athrill_device_esp32_vhci_model;
extern const AthrillDeviceModelOps athrill_device_esp32_wifi_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_uart_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_systimer_model;
extern const AthrillDeviceModelOps athrill_device_esp32s3_timg_model;
extern const AthrillDeviceModelOps athrill_device_pl011_uart_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_aux_model;
extern const AthrillDeviceModelOps athrill_device_bcm_bt_model;
extern const AthrillDeviceModelOps athrill_device_bcm7271_uart_model;
extern const AthrillDeviceModelOps athrill_device_nxp_lpuart_model;
extern const AthrillDeviceModelOps athrill_device_nxp_imx_gpio_model;
extern const AthrillDeviceModelOps athrill_device_nxp_imx_gpt_model;
extern const AthrillDeviceModelOps athrill_device_nxp_imx_edma_model;
extern const AthrillDeviceModelOps athrill_device_nxp_flexio_model;
extern const AthrillDeviceModelOps athrill_device_nxp_flexcan_model;
extern const AthrillDeviceModelOps athrill_device_nxp_imx_adc_model;
extern const AthrillDeviceModelOps athrill_device_nxp_lpi2c_model;
extern const AthrillDeviceModelOps athrill_device_nxp_lpspi_model;
extern const AthrillDeviceModelOps athrill_device_nxp_usdhc_model;
extern const AthrillDeviceModelOps athrill_device_nxp_imx_qtimer_model;
void athrill_device_pl011_release_console(void *instance);
extern const AthrillDeviceModelOps athrill_device_virtio_net_model;
extern const AthrillDeviceModelOps athrill_device_cadence_gem_model;
extern const AthrillDeviceModelOps athrill_device_virtio_block_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_gpio_model;
extern const AthrillDeviceModelOps athrill_device_brcmstb_gpio_model;
extern const AthrillDeviceModelOps athrill_device_brcmstb_rescal_model;
extern const AthrillDeviceModelOps athrill_device_brcmstb_reset_model;
extern const AthrillDeviceModelOps athrill_device_bcm2712_mip_model;
extern const AthrillDeviceModelOps athrill_device_bcm2712_pcie_model;
extern const AthrillDeviceModelOps athrill_device_rp1_model;
extern const AthrillDeviceModelOps athrill_device_rp1_gpio_model;
extern const AthrillDeviceModelOps athrill_device_rp1_pwm_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_spi_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_pwm_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_i2c_model;
extern const AthrillDeviceModelOps athrill_device_dw_i2c_model;
extern const AthrillDeviceModelOps athrill_device_dw_ssi_model;
extern const AthrillDeviceModelOps athrill_device_dw_axi_dmac_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_mailbox_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_dma_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_sdhost_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_sdhci_model;
extern const AthrillDeviceModelOps athrill_device_bcm2711_emmc2_model;
extern const AthrillDeviceModelOps athrill_device_bcm2712_sdhci_model;
extern const AthrillDeviceModelOps athrill_device_sdio_card_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_pm_model;
extern const AthrillDeviceModelOps athrill_device_bcm2835_usb_model;
extern const AthrillDeviceModelOps athrill_device_xhci_model;
extern const AthrillDeviceModelOps athrill_device_dwc3_model;
extern const AthrillDeviceModelOps athrill_device_usb_acm_model;
extern const AthrillDeviceModelOps athrill_device_mcp2515_model;
extern const AthrillDeviceModelOps athrill_device_w5500_model;
extern const AthrillDeviceModelOps athrill_device_raspimouse_pulse_counter_model;
extern const AthrillDeviceModelOps athrill_device_mcp3204_model;
extern const AthrillDeviceModelOps athrill_device_ads7957_model;
extern const AthrillDeviceModelOps athrill_device_ev3_ports_model;
extern const AthrillDeviceModelOps athrill_device_ev3_input_model;
extern const AthrillDeviceModelOps athrill_device_ev3_uart_sensor_model;
extern const AthrillDeviceModelOps athrill_device_raspimouse_light_sensors_model;
extern const AthrillDeviceModelOps athrill_device_bench_sensor_model;
extern const AthrillDeviceModelOps athrill_device_gpio_high_model;
extern const AthrillDeviceModelOps athrill_device_gpio_keys_model;
const AthrillDeviceNode *athrill_device_next_child(const AthrillDeviceNode *parent, uint32 *cursor);
extern const AthrillDeviceModelOps athrill_device_esc_fault_bypass_model;
extern const AthrillDeviceModelOps athrill_device_dshot_esc_model;
extern const AthrillDeviceModelOps athrill_device_esc_fault_schedule_model;
extern const AthrillDeviceModelOps athrill_device_stm32_adc_model;
extern const AthrillDeviceModelOps athrill_device_stm32_i2c_model;
extern const AthrillDeviceModelOps athrill_device_stm32_spi_model;
extern const AthrillDeviceModelOps athrill_device_stm32h7_spi_model;
extern const AthrillDeviceModelOps athrill_device_stm32_uart_model;
extern const AthrillDeviceModelOps athrill_device_stm32_tim_model;
extern const AthrillDeviceModelOps athrill_device_pwm_actuator_model;
extern const AthrillDeviceModelOps athrill_device_pwm_beeper_model;
void pwm_beeper_finish(void *instance);

static inline sint32 athrill_device_connect_value_source(
	const AthrillDeviceNode *node, const AthrillDeviceConnectArgs *args,
	AthrillDeviceValueSource *source)
{
	const void *property;
	uint32 size;
	if (node->ops->get_property(node->context, "value-source", &property,
		&size) != 0) {
		return 0;
	}
	if (size != sizeof(uint32) || args->resources->get_value_source == NULL ||
	    args->resources->get_value_source(args->context, "value-source",
		    source) != 0) {
		return -1;
	}
	return 0;
}

/* ABI 1.24: use a time-resolved sample when the source offers one, otherwise
 * retain the pre-1.24 latest-sample behaviour. */
static inline sint32 athrill_device_sensor_sample_at(
	const AthrillDeviceValueSource *source, uint64 time,
	AthrillDeviceSensorSample *sample)
{
	const AthrillDeviceValueProviderOps *ops = source->ops;
	if (ops != NULL && ops->abi_major == ATHRILL_DEVICE_ABI_MAJOR &&
	    ops->abi_minor >= 24U &&
	    ops->struct_size >= offsetof(AthrillDeviceValueProviderOps,
	    sensor_sample_at) + sizeof(ops->sensor_sample_at) &&
	    ops->sensor_sample_at != NULL &&
	    ops->sensor_sample_at(source->instance, time, sample) == 0) {
		return 0;
	}
	if (ops != NULL && ops->sensor_sample != NULL) {
		return ops->sensor_sample(source->instance, sample);
	}
	return -1;
}

#endif
