#!/bin/sh
# Stock PX4 px4_fmu-v5 on the emulated Pixhawk 4 (light: BMI055 only), flying PX4's Gazebo x500 with gz-sim in
# the Athrill process (board/gazebo/README.md):
#   run.sh <px4_fmu-v5_default.elf> <athrill3> <libhako_sensor_device_gz>
# Run it inside the pixi environment of board/gazebo (gz-sim, dtc). PX4's Gazebo models are taken from
# PX4_GZ_MODELS (default: PX4-gazebo-models/models next to athrill-device).
# The first run makes the SD card with the x500 parameters and boots PX4 once to store them in fram.bin
# (a minute or two); every run then flies, with MAVLink on TCP 127.0.0.1:5760. Stop with Ctrl+C.
# Start again from scratch: rm fram.bin sd.img
set -e
if [ $# -ne 3 ]; then
	echo "usage: $0 <px4_fmu-v5_default.elf> <athrill3> <libhako_sensor_device_gz>" >&2
	exit 1
fi
abs() { echo "$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"; }
ELF=$(abs "$1")
ATHRILL=$(abs "$2")
DEVICE=$(abs "$3")
DIR=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$DIR/../../../.." && pwd)
WORK=$(cd "$REPO/.." && pwd)
STM32_EXAMPLES=$WORK/athrill-target-stm32/examples
PX4_GZ_MODELS=${PX4_GZ_MODELS:-$WORK/PX4-gazebo-models/models}
BASE_DTB=$REPO/boards/pixhawk4/pixhawk4-hakoniwa.dtb
cd "$DIR"
for f in "$ELF" "$ATHRILL" "$DEVICE" "$BASE_DTB" "$STM32_EXAMPLES/px4-sih/make-sd-image.sh" "$PX4_GZ_MODELS/x500/model.sdf"; do
	if [ ! -e "$f" ]; then
		echo "missing: $f" >&2
		exit 1
	fi
done
command -v dtc > /dev/null || { echo "dtc not found: run inside the pixi environment of board/gazebo" >&2; exit 1; }

# The light board: the committed Pixhawk 4 Hakoniwa DTB with this directory's overlay.
{ dtc -q -I dtb -O dts "$BASE_DTB"; cat pixhawk4-hakoniwa-sensors-lite.overlay; } > lite.pre.dts
dtc -q -I dts -O dtb -o pixhawk4-hakoniwa-sensors-lite.dtb lite.pre.dts
sed "s|@PX4_GZ_MODELS@|$PX4_GZ_MODELS|" gz-x500.json.in > gz-x500-run.json

board_config() {	# configuration, dtb -> configuration of this run
	{ cat "$1"
	  echo "DEVICE_CONFIG_STM32_FRAM_FILE $DIR/fram.bin"
	  echo "DEVICE_CONFIG_STM32_SDCARD_IMAGE $DIR/sd.img"
	  echo "DEVICE_CONFIG_DEVICE_TREE $2"
	  echo "DEVICE_CONFIG_DEVICE_PLUGIN_0 hakoniwa%2Csensor-device=$DEVICE"; } > "$3"
}
if [ ! -e sd.img ]; then
	rm -f sd.img.blank
	"$STM32_EXAMPLES/px4-sih/make-sd-image.sh" "$DIR/sd.img.blank" > /dev/null
	python3 "$STM32_EXAMPLES/px4-hakoniwa/put-sd-file.py" sd.img.blank x500-gz-params.sh X500.SH
	mv sd.img.blank sd.img
fi
if [ ! -e fram.bin ]; then
	echo "first boot: the x500 parameters into fram.bin ..."
	board_config first-boot-config.txt "$BASE_DTB" first-boot-config-run.txt
	"$ATHRILL" -c1 -m memory.txt -d first-boot-config-run.txt -t 8640000000 "$ELF" > first-boot.log 2>&1 || true
	if ! grep -q "SYS_AUTOSTART: curr: 0 -> new: 4019" first-boot.log || grep -aq "Parameter .* not found" first-boot.log; then
		echo "first boot failed, see $DIR/first-boot.log" >&2
		rm -f fram.bin
		exit 1
	fi
fi
board_config device_config.txt "$DIR/pixhawk4-hakoniwa-sensors-lite.dtb" device_config-run.txt
{ echo "HAKO_AIRCRAFT_CONFIG_PATH $DIR/gz-x500-run.json"
  echo "HAKO_SENSOR_DEVICE_SENSORS $DIR/sensors/sensors.json"
  echo "DEVICE_CONFIG_DEVICE_PLUGIN_1 hakoniwa%2Csensor-instance=$DEVICE"; } >> device_config-run.txt
echo "PX4 on Athrill with Gazebo in process; MAVLink on TCP 127.0.0.1:5760"
exec "$ATHRILL" -c1 -m memory.txt -d device_config-run.txt -t "${ATHRILL_TICKS:--1}" "$ELF"
