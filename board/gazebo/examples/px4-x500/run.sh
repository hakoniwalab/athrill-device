#!/bin/sh
# Stock PX4 px4_fmu-v5 on the emulated Pixhawk 4 (light: BMI055 only), flying PX4's Gazebo x500 with gz-sim in
# the Athrill process (board/gazebo/README.md):
#   run.sh <px4_fmu-v5_default.elf> <athrill3> <libhako_sensor_device_gz> [extra-config]
# Run it inside the pixi environment of board/gazebo (gz-sim, dtc). PX4's Gazebo models are taken from
# PX4_GZ_MODELS (default: PX4-gazebo-models/models next to athrill-device).
# The first run makes the SD card with the x500 parameters and boots PX4 once to store them in fram.bin
# (a minute or two); every run then flies. Stop with Ctrl+C. Start again from scratch: rm fram.bin sd.img
#
# Settings (environment):
#   MAVLINK_TCP_PORT       PX4's TELEM1 MAVLink on this TCP port (default 5760), e.g. for QGroundControl
#   MAVLINK_UDP_PEERS      send TELEM1 over UDP to these IPv4@port peers instead of serving TCP (separated by spaces),
#                          e.g. "127.0.0.1@19410 127.0.0.1@14550" for Hawkeye and QGroundControl at the same time
#   MAVLINK_TCP_PORT2      also TELEM2 on this TCP port (default: none), for a second client at the same time
#   SENSOR_MODELS          airsim (default: sensors/) or gazebo (sensors-gazebo/: Gazebo's own sensor models; the
#                          device must be built with HAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR)
#   ATHRILL_WORK_DIR       where fram.bin, sd.img and the run's files are kept (default: this directory)
#   ATHRILL_PREPARE_ONLY   1: make sd.img and fram.bin, then stop
#   ATHRILL_OPTIONS        options for athrill3 before the ELF, e.g. "--hakoniwa athrill --pdudef PDUDEF
#                          --real-sleep-msec 10" for a Hakoniwa viewer at real time
#   HAKO_GZ_LOG_RECORD_PATH  a directory for Gazebo's own log of the world (gz sim -g playback)
#   ATHRILL_TARGET_ROOT    athrill-target-stm32 (its SD-card scripts; default: next to athrill-device)
# extra-config: lines appended to the flight's configuration (e.g. HAKO_SENSOR_DEVICE_PUBLISH_ASSET athrill).
set -e
if [ $# -lt 3 ] || [ $# -gt 4 ]; then
	echo "usage: $0 <px4_fmu-v5_default.elf> <athrill3> <libhako_sensor_device_gz> [extra-config]" >&2
	exit 1
fi
abs() { echo "$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"; }
ELF=$(abs "$1")
ATHRILL=$(abs "$2")
DEVICE=$(abs "$3")
EXTRA=
if [ $# -eq 4 ]; then
	EXTRA=$(abs "$4")
fi
DIR=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$DIR/../../../.." && pwd)
WORK=$(cd "$REPO/.." && pwd)
STM32_EXAMPLES=${ATHRILL_TARGET_ROOT:-$WORK/athrill-target-stm32}/examples
PX4_GZ_MODELS=${PX4_GZ_MODELS:-$WORK/PX4-gazebo-models/models}
BASE_DTB=$REPO/boards/pixhawk4/pixhawk4-hakoniwa.dtb
WORK_DIR=${ATHRILL_WORK_DIR:-$DIR}
case "${SENSOR_MODELS:-airsim}" in
airsim) SENSORS=$DIR/sensors/sensors.json ;;
gazebo) SENSORS=$DIR/sensors-gazebo/sensors.json ;;
*) echo "SENSOR_MODELS must be airsim or gazebo: $SENSOR_MODELS" >&2; exit 1 ;;
esac
mkdir -p "$WORK_DIR"
WORK_DIR=$(cd "$WORK_DIR" && pwd)
for f in "$ELF" "$ATHRILL" "$DEVICE" "$BASE_DTB" "$STM32_EXAMPLES/px4-sih/make-sd-image.sh" "$PX4_GZ_MODELS/x500/model.sdf"; do
	if [ ! -e "$f" ]; then
		echo "missing: $f" >&2
		exit 1
	fi
done
command -v dtc > /dev/null || { echo "dtc not found: run inside the pixi environment of board/gazebo" >&2; exit 1; }
cd "$WORK_DIR"

# The light board: the committed Pixhawk 4 Hakoniwa DTB with this directory's overlay.
{ dtc -q -I dtb -O dts "$BASE_DTB"; cat "$DIR/pixhawk4-hakoniwa-sensors-lite.overlay"; } > lite.pre.dts
dtc -q -I dts -O dtb -o pixhawk4-hakoniwa-sensors-lite.dtb lite.pre.dts
sed "s|@PX4_GZ_MODELS@|$PX4_GZ_MODELS|" "$DIR/gz-x500.json.in" > gz-x500-run.json

board_config() {	# configuration, dtb -> configuration of this run
	{ cat "$1"
	  echo "DEVICE_CONFIG_STM32_FRAM_FILE $WORK_DIR/fram.bin"
	  echo "DEVICE_CONFIG_STM32_SDCARD_IMAGE $WORK_DIR/sd.img"
	  echo "DEVICE_CONFIG_DEVICE_TREE $2"
	  echo "DEVICE_CONFIG_DEVICE_PLUGIN_0 hakoniwa%2Csensor-device=$DEVICE"; } > "$3"
}
if [ ! -e sd.img ]; then
	rm -f sd.img.blank
	"$STM32_EXAMPLES/px4-sih/make-sd-image.sh" "$WORK_DIR/sd.img.blank" > /dev/null
	python3 "$STM32_EXAMPLES/px4-hakoniwa/put-sd-file.py" sd.img.blank "$DIR/x500-gz-params.sh" X500.SH
	mv sd.img.blank sd.img
fi
if [ ! -e fram.bin ]; then
	echo "first boot: the x500 parameters into fram.bin ..."
	board_config "$DIR/first-boot-config.txt" "$BASE_DTB" first-boot-config-run.txt
	echo "DEVICE_CONFIG_STM32_UART_RX_FILE $DIR/first-boot.nsh" >> first-boot-config-run.txt
	"$ATHRILL" -c1 -m "$DIR/memory.txt" -d first-boot-config-run.txt -t 8640000000 "$ELF" > first-boot.log 2>&1 || true
	if ! grep -q "SYS_AUTOSTART: curr: 0 -> new: 4019" first-boot.log || grep -aq "Parameter .* not found" first-boot.log; then
		echo "first boot failed, see $WORK_DIR/first-boot.log" >&2
		rm -f fram.bin
		exit 1
	fi
fi
if [ "${ATHRILL_PREPARE_ONLY:-0}" = 1 ]; then
	echo "prepared: $WORK_DIR/fram.bin and $WORK_DIR/sd.img"
	exit 0
fi
board_config "$DIR/device_config.txt" "$WORK_DIR/pixhawk4-hakoniwa-sensors-lite.dtb" device_config-run.txt
# TELEM1 (UART2) is either a TCP listener or a UDP sender; athrill-device refuses both keys on one UART.
MAVLINK="TCP 127.0.0.1:${MAVLINK_TCP_PORT:-5760}"
if [ -n "${MAVLINK_UDP_PEERS:-}" ]; then
	MAVLINK="UDP to $MAVLINK_UDP_PEERS"
fi
{ if [ -n "${MAVLINK_UDP_PEERS:-}" ]; then
	peer_number=0
	for peer in $MAVLINK_UDP_PEERS; do
		peer_number=$((peer_number + 1))
		echo "DEVICE_CONFIG_STM32_UART2_UDP_PEER_$peer_number $peer"
	done
  else
	echo "DEVICE_CONFIG_STM32_UART2_TCP_PORT ${MAVLINK_TCP_PORT:-5760}"
  fi
  if [ -n "${MAVLINK_TCP_PORT2:-}" ]; then echo "DEVICE_CONFIG_STM32_UART3_TCP_PORT $MAVLINK_TCP_PORT2"; fi
  echo "HAKO_AIRCRAFT_CONFIG_PATH $WORK_DIR/gz-x500-run.json"
  echo "HAKO_SENSOR_DEVICE_SENSORS $SENSORS"
  echo "DEVICE_CONFIG_DEVICE_PLUGIN_1 hakoniwa%2Csensor-instance=$DEVICE"; } >> device_config-run.txt
if [ -n "$EXTRA" ]; then
	cat "$EXTRA" >> device_config-run.txt
fi
echo "PX4 on Athrill with Gazebo in process, ${SENSOR_MODELS:-airsim} sensor models; MAVLink on $MAVLINK${MAVLINK_TCP_PORT2:+ and TCP $MAVLINK_TCP_PORT2}"
# shellcheck disable=SC2086
exec "$ATHRILL" ${ATHRILL_OPTIONS:-} -c1 -m "$DIR/memory.txt" -d device_config-run.txt -t "${ATHRILL_TICKS:--1}" "$ELF"
