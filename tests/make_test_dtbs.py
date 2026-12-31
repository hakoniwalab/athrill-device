#!/usr/bin/env python3
"""Emit deterministic, small DTB v17 fixtures (no host dtc dependency)."""
from __future__ import annotations

import pathlib
import struct
import sys

BEGIN_NODE, END_NODE, PROP, END = 1, 2, 3, 9


def be32(*values: int) -> bytes:
    return b"".join(struct.pack(">I", value) for value in values)


def strings(*values: str) -> bytes:
    return b"".join(value.encode() + b"\0" for value in values)


PROPERTY_NAMES = [
    "compatible", "#address-cells", "#size-cells", "#clock-cells",
    "#interrupt-cells", "#gpio-cells", "#dma-cells", "#pwm-cells", "phandle", "reg",
    "ranges", "clocks", "interrupt-controller", "interrupt-parent",
    "interrupts", "interrupt-names", "test-gpios", "dmas", "dma-names",
    "spi-max-frequency", "cs-gpios", "athrill,vref-microvolt", "athrill,test-resources",
    "athrill,test-spi-child", "athrill,test-i2c-child",
    "athrill,test-uart-child", "status", "size",
    "int-gpios", "axis-align-x", "pwms", "pwm-names",
    "athrill,stm32h7-timer", "dma-channels", "dma-masters", "dma-requests",
    "value-source", "fault-model",
    "athrill,test-chip-only",
    "athrill,usb-input", "athrill,screen-input", "athrill,framebuffer-memory",
    "athrill,framebuffer-size", "athrill,pinmux", "athrill,kick-disabled",
    "clock-frequency", "enable-gpios", "gpios",
    "device_type", "msi-ranges", "num-lanes", "athrill,structural", "gpio-controller",
    "athrill,clock-frequencies", "athrill,console-channel", "athrill,fifo-limits",
    "athrill,window", "jedec-id", "athrill,flash", "athrill,flash-boot-protection",
    "athrill,reset-controller", "athrill,reset-causes",
    "athrill,output-signals", "athrill,output-gpios", "label", "linux,code",
    "athrill,full-scale-microvolt", "io-channels", "#io-channel-cells", "led-gpios",
    "athrill,ambient-microvolt", "athrill,reflection-microvolt",
    "athrill,alternate-gpios", "athrill,alternate-pins",
    "athrill,usb2-ports", "athrill,usb3-ports", "athrill,bus",
]
STRING_BLOCK = strings(*PROPERTY_NAMES)
STRING_OFFSETS: dict[str, int] = {}
at = 0
for item in PROPERTY_NAMES:
    STRING_OFFSETS[item] = at
    at += len(item) + 1


def node(name: str, props: list[tuple[str, bytes]], children: list[bytes]) -> bytes:
    result = be32(BEGIN_NODE) + name.encode() + b"\0"
    result += b"\0" * (-len(result) % 4)
    for prop_name, value in props:
        result += be32(PROP, len(value), STRING_OFFSETS[prop_name]) + value
        result += b"\0" * (-len(result) % 4)
    result += b"".join(children) + be32(END_NODE)
    return result


def make_blob(root: bytes) -> bytes:
    structure = root + be32(END)
    reserve = b"\0" * 16
    struct_offset = 40 + len(reserve)
    strings_offset = struct_offset + len(structure)
    total = strings_offset + len(STRING_BLOCK)
    header = be32(0xD00DFEED, total, struct_offset, strings_offset, 40,
                  17, 16, 0, len(STRING_BLOCK), len(structure))
    return header + reserve + structure + STRING_BLOCK


def board(children: list[bytes], address_cells: int = 1,
          size_cells: int = 1) -> bytes:
    return node("", [("compatible", strings("athrill,test-board")),
                     ("#address-cells", be32(address_cells)),
                     ("#size-cells", be32(size_cells))], children)


def provider(name: str, phandle: int, cells_name: str,
             cell_count: int, dependency: int | None = None,
             disabled: bool = False) -> bytes:
    props = [("compatible", strings("fixed-clock")),
             (cells_name, be32(cell_count)), ("phandle", be32(phandle))]
    if dependency is not None:
        props.append(("clocks", be32(dependency)))
    if disabled:
        props.append(("status", strings("disabled")))
    return node(name, props, [])


def clock(name: str, phandle: int, dependency: int | None = None) -> bytes:
    return provider(name, phandle, "#clock-cells", 0, dependency)


def device(name: str, address: int, size: int, clock_handle: int | None = None,
           compatible: str = "athrill,test-mmio",
           extra: list[tuple[str, bytes]] | None = None) -> bytes:
    props = [("compatible", strings(compatible)),
             ("reg", be32(address, size))]
    if clock_handle is not None:
        props.append(("clocks", be32(clock_handle)))
    if extra:
        props.extend(extra)
    return node(name, props, [])


def bus_controller(kind: str, address: int, children: list[bytes],
                   expected_property: str | None = None,
                   expected: int = 0) -> bytes:
    props = [("compatible", strings(f"athrill,test-{kind}-controller")),
             ("reg", be32(address, 0x100)),
             ("#address-cells", be32(1)), ("#size-cells", be32(0))]
    if expected_property:
        props.append((expected_property, be32(expected)))
    return node(f"{kind}@{address:x}", props, children)


def peripheral(name: str, address: int | None = None,
               spi: bool = False) -> bytes:
    props = [("compatible", strings("athrill,test-peripheral"))]
    if address is not None:
        props.append(("reg", be32(address)))
    if spi:
        props.append(("spi-max-frequency", be32(1_000_000)))
    return node(name, props, [])


def main() -> None:
    output = pathlib.Path(sys.argv[1])
    output.mkdir(parents=True, exist_ok=True)
    resources = device("device@1000", 0x1000, 0x100, extra=[
        ("interrupt-parent", be32(2)), ("interrupts", be32(17)),
        ("interrupt-names", strings("irq")),
        ("test-gpios", be32(3, 5, 1)),
        ("dmas", be32(4, 9)), ("dma-names", strings("rx")),
        ("athrill,test-resources", b""),
    ])
    wiring = board([
        bus_controller("spi", 0x2000,
                       [peripheral("chip@0", 0, spi=True)],
                       "athrill,test-spi-child", 0),
        bus_controller("i2c", 0x3000,
                       [peripheral("chip@e", 0x0E)],
                       "athrill,test-i2c-child", 0x0E),
        bus_controller("uart", 0x4000,
                       [peripheral("peer")],
                       "athrill,test-uart-child", 0),
    ])
    fram = board([
        bus_controller("spi", 0x2000, [node("fram@0", [
            ("compatible", strings("infineon,fm25xxx")),
            ("reg", be32(0)),
            ("spi-max-frequency", be32(20_000_000)),
            ("size", be32(32768)),
        ], [])]),
    ])
    barometer = board([
        bus_controller("spi", 0x2000, [node("pressure@0", [
            ("compatible", strings("meas,ms5611")),
            ("reg", be32(0)),
            ("spi-max-frequency", be32(20_000_000)),
        ], [])]),
    ])
    magnetometer = board([
        node("bench-sensor-source", [
            ("compatible", strings("athrill,bench-sensor-source")),
            ("phandle", be32(9)),
        ], []),
        bus_controller("i2c", 0x3000, [node("magnetometer@e", [
            ("compatible", strings("isentek,ist8310")),
            ("reg", be32(0x0e)),
            ("value-source", be32(9)),
        ], [])]),
    ])
    bmm150 = node("", [
        ("compatible", strings("athrill,test-board")),
        ("#address-cells", be32(1)),
        ("#size-cells", be32(1)),
        ("athrill,test-chip-only", b""),
    ], [
        node("bench-sensor-source", [
            ("compatible", strings("athrill,bench-sensor-source")),
            ("phandle", be32(9)),
        ], []),
        bus_controller("i2c", 0x3000, [node("magnetometer@10", [
            ("compatible", strings("bosch,bmm150")),
            ("reg", be32(0x10)),
            ("value-source", be32(9)),
        ], [])]),
    ])
    gps = board([
        bus_controller("uart", 0x4000, [node("gnss", [
            ("compatible", strings("u-blox,m8")),
        ], [])]),
    ])
    imu = board([
        provider("gpio", 3, "#gpio-cells", 2),
        bus_controller("spi", 0x2000, [node("imu@0", [
            ("compatible", strings("invensense,icm20689")),
            ("reg", be32(0)),
            ("spi-max-frequency", be32(8_000_000)),
            ("int-gpios", be32(3, 4, 0)),
            ("axis-align-x", be32(2)),
        ], [])]),
    ])
    adis16470_children = [
        provider("intc", 2, "#interrupt-cells", 1),
        node("gpio@40020000", [
            ("compatible", strings("st,stm32-gpio")),
            ("reg", be32(0x40020000, 0x400)),
            ("#gpio-cells", be32(2)),
            ("phandle", be32(3)),
        ], []),
        node("interrupt-controller@40013c00", [
            ("compatible", strings("st,stm32-exti")),
            ("reg", be32(0x40013c00, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(6, 7, 8, 9, 10, 23, 40)),
            ("interrupt-names", strings("line0", "line1", "line2",
                                        "line3", "line4", "line5-9",
                                        "line10-15")),
        ], []),
        bus_controller("spi", 0x2000, [node("imu@0", [
            ("compatible", strings("adi,adis16470")),
            ("reg", be32(0)),
            ("spi-max-frequency", be32(1_000_000)),
            ("int-gpios", be32(3, 4, 0)),
        ], [])], "athrill,test-spi-child", 0),
    ]
    adis16470 = node("", [
        ("compatible", strings("athrill,test-board")),
        ("#address-cells", be32(1)),
        ("#size-cells", be32(1)),
        ("athrill,test-chip-only", b""),
    ], adis16470_children)
    icp201xx = node("", [
        ("compatible", strings("athrill,test-board")),
        ("#address-cells", be32(1)),
        ("#size-cells", be32(1)),
        ("athrill,test-chip-only", b""),
    ], [bus_controller("i2c", 0x3000, [node("pressure@64", [
        ("compatible", strings("invensense,icp201xx")),
        ("reg", be32(0x64)),
    ], [])], "athrill,test-i2c-child", 0x64)])
    gpio = board([node("gpio@40020000", [
        ("compatible", strings("st,stm32-gpio")),
        ("reg", be32(0x40020000, 0x400)),
        ("#gpio-cells", be32(2)),
        ("phandle", be32(3)),
    ], [])])
    exti = board([
        provider("intc", 2, "#interrupt-cells", 1),
        node("interrupt-controller@40013c00", [
            ("compatible", strings("st,stm32-exti")),
            ("reg", be32(0x40013c00, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(6, 7, 8, 9, 10, 23, 40)),
            ("interrupt-names", strings("line0", "line1", "line2",
                                        "line3", "line4", "line5-9",
                                        "line10-15")),
        ], []),
    ])
    stm32_pins = board([provider("intc", 2, "#interrupt-cells", 1)] + [
        child for ports, exti_base, syscfg, first in ((0x40020000, 0x40013c00, 0x40013800, 0),
                                                      (0x58020000, 0x58000000, 0x58000400, 100))
        for child in [
            device(f"gpio@{port:x}", port, 0x400, compatible="st,stm32-gpio",
                   extra=[("#gpio-cells", be32(2))]) for port in (ports, ports + 0x400)
        ] + [
            device(f"syscfg@{syscfg:x}", syscfg, 0x400, compatible="st,stm32f7-syscfg"),
            device(f"interrupt-controller@{exti_base:x}", exti_base, 0x400, compatible="st,stm32-exti",
                   extra=[("interrupt-parent", be32(2)),
                          ("interrupts", be32(*(first + n for n in (6, 7, 8, 9, 10, 23, 40)))),
                          ("interrupt-names", strings("line0", "line1", "line2", "line3", "line4",
                                                      "line5-9", "line10-15"))]),
        ]])
    runtime_isolation = board([
        provider("intc", 2, "#interrupt-cells", 1),
        device("syscfg@40013800", 0x40013800, 0x400, compatible="st,stm32f7-syscfg"),
        node("interrupt-controller@40013c00", [
            ("compatible", strings("st,stm32-exti")),
            ("reg", be32(0x40013c00, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(6, 7, 8, 9, 10, 23, 40)),
            ("interrupt-names", strings("line0", "line1", "line2", "line3", "line4",
                                        "line5-9", "line10-15")),
        ], []),
        device("spi@40013000", 0x40013000, 0x400, compatible="st,stm32-spi",
               extra=[("interrupt-parent", be32(2)), ("interrupts", be32(35)),
                      ("#address-cells", be32(1)), ("#size-cells", be32(0))]),
        device("spi@40003800", 0x40003800, 0x400, compatible="st,stm32h7-spi",
               extra=[("interrupt-parent", be32(2)), ("interrupts", be32(36)),
                      ("#address-cells", be32(1)), ("#size-cells", be32(0))]),
        device("serial@40011000", 0x40011000, 0x400, compatible="st,stm32-uart",
               extra=[("interrupt-parent", be32(2)), ("interrupts", be32(37)),
                      ("#address-cells", be32(1)), ("#size-cells", be32(0))]),
        device("serial@40004400", 0x40004400, 0x400, compatible="st,stm32-uart",
               extra=[("interrupt-parent", be32(2)), ("interrupts", be32(38)),
                      ("#address-cells", be32(1)), ("#size-cells", be32(0))]),
    ])
    beeper_devices = [
        provider("intc", 2, "#interrupt-cells", 1),
        device("syscon@1c14000", 0x01c14000, 0x1000, compatible="ti,da850-syscfg0",
               extra=[("athrill,kick-disabled", b"")]),
        device("gpio@1e26000", 0x01e26000, 0x1000, compatible="ti,dm6441-gpio",
               extra=[("phandle", be32(3)), ("#gpio-cells", be32(2)),
                      ("interrupt-parent", be32(2)), ("interrupts", be32(*range(42, 51)))]),
        device("pwm@1f00000", 0x01f00000, 0x2000, compatible="ti,am1808-ehrpwm",
               extra=[("phandle", be32(5)), ("#pwm-cells", be32(1)),
                      ("clock-frequency", be32(150_000_000)),
                      ("athrill,pinmux", be32(3, 0, 2, 3, 1, 2)),
                      ("interrupt-parent", be32(2)), ("interrupts", be32(63, 64))]),
    ]
    beeper = [("compatible", strings("pwm-beeper")), ("pwms", be32(5, 2))]
    timer_devices = [
        provider("intc", 2, "#interrupt-cells", 1),
        node("timers@40000800", [
            ("compatible", strings("st,stm32-timers")),
            ("reg", be32(0x40000800, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(30)),
            ("interrupt-names", strings("global")),
        ], [node("pwm", [
            ("compatible", strings("st,stm32-pwm")),
            ("#pwm-cells", be32(3)),
            ("phandle", be32(5)),
        ], [])]),
    ]
    timer_pwm = board(timer_devices + [
        node("pwm-actuator-map", [
            ("compatible", strings("athrill,pwm-actuator-map")),
            ("pwms", be32(5, 1, 20_000_000, 0)),
            ("pwm-names", strings("FMU_CH1")),
        ], []),
    ])
    timer_h7_pwm = board([
        provider("intc", 2, "#interrupt-cells", 1),
        node("timers@40010000", [
            ("compatible", strings("st,stm32-timers")),
            ("athrill,stm32h7-timer", b""),
            ("reg", be32(0x40010000, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(25, 27, 26, 24)),
            ("interrupt-names", strings("up", "cc", "trgcom", "brk")),
        ], [node("pwm", [
            ("compatible", strings("st,stm32-pwm")),
            ("#pwm-cells", be32(3)),
            ("phandle", be32(5)),
        ], [])]),
        node("pwm-actuator-map", [
            ("compatible", strings("athrill,pwm-actuator-map")),
            ("pwms", be32(5, 1, 20_000_000, 0)),
            ("pwm-names", strings("FMU_CH1")),
        ], []),
    ])
    tick_skip_runtime = board([
        provider("intc", 2, "#interrupt-cells", 1),
        provider("dma", 4, "#dma-cells", 1),
        node("timer@40000000", [
            ("compatible", strings("st,stm32-timers")),
            ("reg", be32(0x40000000, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(28)),
            ("interrupt-names", strings("global")),
        ], []),
        node("serial@40011000", [
            ("compatible", strings("st,stm32-uart")),
            ("reg", be32(0x40011000, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(37)),
            ("dmas", be32(4, 7, 4, 8)),
            ("dma-names", strings("tx", "rx")),
        ], []),
        node("gpio@40020000", [
            ("compatible", strings("st,stm32-gpio")),
            ("reg", be32(0x40020000, 0x400)),
            ("#gpio-cells", be32(2)),
            ("phandle", be32(3)),
        ], []),
    ])
    # tests/test_tick_skip.c "pwm": a timer with a PWM output read by a
    # pwm-actuator-map, its PWM dependent under tick skip.
    tick_skip_pwm = board([
        provider("intc", 2, "#interrupt-cells", 1),
        node("timers@40000000", [
            ("compatible", strings("st,stm32-timers")),
            ("reg", be32(0x40000000, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(28)),
            ("interrupt-names", strings("global")),
        ], [node("pwm", [
            ("compatible", strings("st,stm32-pwm")),
            ("#pwm-cells", be32(3)),
            ("phandle", be32(5)),
        ], [])]),
        node("pwm-actuator-map", [
            ("compatible", strings("athrill,pwm-actuator-map")),
            ("pwms", be32(5, 1, 20_000_000, 0)),
            ("pwm-names", strings("FMU_CH1")),
        ], []),
    ])
    # tests/test_tick_skip.c "dshot": PX4's DShot on TIM1 of a Pixhawk 4,
    # the timer's update DMA request served by the DMA2 model (stream 5,
    # channel 6), as in the board's devicetree.
    tick_skip_dshot = board([
        provider("intc", 2, "#interrupt-cells", 1),
        node("dma-controller@40026400", [
            ("compatible", strings("st,stm32-dma-v1")),
            ("reg", be32(0x40026400, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(56, 57, 58, 59, 60, 68, 69, 70)),
            ("#dma-cells", be32(4)),
            ("phandle", be32(9)),
        ], []),
        node("timers@40010000", [
            ("compatible", strings("st,stm32-timers")),
            ("reg", be32(0x40010000, 0x400)),
            ("interrupt-parent", be32(2)),
            ("interrupts", be32(25, 27, 26, 24)),
            ("interrupt-names", strings("up", "cc", "trgcom", "brk")),
            ("dmas", be32(9, 5, 6, 0, 0)),
            ("dma-names", strings("up")),
        ], []),
    ])
    # tests/test_esc_fault.c: the ABI 1.20 ESC fault entry point. The
    # consumer (an ESC stand-in) comes first in each tree, so only the
    # fault-model dependency connects its fault model before it.
    def esc_consumer(fault: int | None, address: int = 0x6000,
                     phandle: int | None = None) -> bytes:
        extra = []
        if fault is not None:
            extra.append(("fault-model", be32(fault)))
        if phandle is not None:
            extra.append(("phandle", be32(phandle)))
        return device(f"esc@{address:x}", address, 0x100,
                      compatible="athrill,test-esc-consumer", extra=extra)
    esc_fault_bypass = board([
        esc_consumer(5),
        node("esc-fault", [("compatible", strings("athrill,esc-fault-bypass")),
                           ("phandle", be32(5))], []),
    ])
    esc_fault_none = board([esc_consumer(None)])
    esc_fault_plugin = board([
        esc_consumer(6),
        device("fault@6100", 0x6100, 0x100, compatible="athrill,test-esc-fault",
               extra=[("phandle", be32(6))]),
    ])
    esc_fault_missing = board([esc_consumer(9)])
    esc_fault_not_fault = board([
        esc_consumer(7),
        esc_consumer(None, 0x6100, 7),
    ])
    tick_skip_contract = board([
        device("tick-contract@6000", 0x6000, 0x100,
               compatible="athrill,test-tick-contract"),
    ])
    sensor_host_no_wiring = board([
        node("sensor-device", [
            ("compatible", strings("hakoniwa,sensor-device")),
            ("phandle", be32(20)),
        ], []),
        node("gyroscope", [
            ("compatible", strings("bosch,bmg160")),
            ("value-source", be32(20)),
        ], []),
    ])
    sensor_host_direct_wiring = board([
        node("sensor-device", [
            ("compatible", strings("hakoniwa,sensor-device")),
            ("phandle", be32(20)),
        ], [node("bmi055", [
            ("compatible", strings("hakoniwa,sensor-instance")),
            ("phandle", be32(21)),
        ], [])]),
        node("gyroscope", [
            ("compatible", strings("bosch,bmg160")),
            ("value-source", be32(20)),
        ], []),
    ])
    sensor_host_missing_plugin = board([
        node("sensor-device", [
            ("compatible", strings("hakoniwa,sensor-device")),
            ("phandle", be32(20)),
        ], [node("bmi055", [
            ("compatible", strings("hakoniwa,sensor-instance")),
            ("phandle", be32(21)),
        ], [])]),
    ])
    overflow_reg = node("", [
        ("compatible", strings("athrill,test-board")),
        ("#address-cells", be32(2)), ("#size-cells", be32(2)),
    ], [node("device@fffffffffffffff0", [
        ("compatible", strings("athrill,test-mmio")),
        ("reg", be32(0xFFFFFFFF, 0xFFFFFFF0, 0, 0x20)),
    ], [])])
    overflow_ranges = node("", [
        ("compatible", strings("athrill,test-board")),
        ("#address-cells", be32(2)), ("#size-cells", be32(2)),
    ], [node("bus", [
        ("compatible", strings("simple-bus")),
        ("#address-cells", be32(2)), ("#size-cells", be32(2)),
        ("ranges", be32(0, 0, 0xFFFFFFFF, 0xFFFFFF80, 0, 0x100)),
    ], [node("device@0", [
        ("compatible", strings("athrill,test-mmio")),
        ("reg", be32(0, 0, 0, 0x100)),
    ], [])])])
    pci = [("device_type", strings("pci")), ("#address-cells", be32(3))]
    pci_ranges = board([node("bus", [
        ("compatible", strings("simple-bus")),
        ("#address-cells", be32(2)), ("#size-cells", be32(1)),
        ("ranges", be32(2, 0x1000, 0x8000, 0x1000)),
    ], [node("pci", pci + [
        ("#size-cells", be32(2)),
        ("ranges", be32(0x02000000, 1, 0x2000, 2, 0x1100, 0, 0x400)),
    ], [node("device", [
        ("compatible", strings("athrill,test-mmio")),
        ("reg", be32(0x82001000, 1, 0x2040, 0, 0x20)),
    ], [])])])])
    port = pci + [
        ("compatible", strings("brcm,bcm2712-pcie")),
        ("reg", be32(0x1000, 0x9310, 0x80000000, 0x1000000)),
        ("num-lanes", be32(4)), ("#size-cells", be32(2)),
    ]
    rp1 = [("compatible", strings("pci1de4,1")), ("reg", be32(0x10000, 0, 0, 0, 0))]
    root = node("pcie@1000", port, [node("rp1@0", rp1, [])])

    def rp1_board(children: list[bytes], others: list[bytes]) -> bytes:
        chip = node("rp1@0", rp1 + [
            ("#address-cells", be32(2)), ("#size-cells", be32(1)),
            ("phandle", be32(1)), ("interrupt-controller", b""), ("#interrupt-cells", be32(2)),
        ], children)
        ranges = ("ranges", be32(0x02000000, 0, 0x80000000, 0x80000000, 0, 0x1000000))
        return board([node("pcie@1000", port + [ranges], [chip])] + others)

    def rp1_uart(vector: int = 25, outside: bool = False, parent: int = 1) -> bytes:
        def uart(offset: int, irq: int) -> bytes:
            return node(f"uart@c0{offset:x}", [
                ("compatible", strings("arm,pl011")),
                ("reg", be32(0xC0, offset, 0x1000)),
                ("interrupt-parent", be32(parent)), ("interrupts", be32(irq, 4)),
            ], [])

        children = [uart(0x40030000, vector)]
        if outside:
            children.append(uart(0x40400000, 26))
        return rp1_board(children, [provider("intc", 2, "#interrupt-cells", 2)])

    rp1_gem = node("ethernet@c040100000", [
        ("compatible", strings("raspberrypi,rp1-gem", "cdns,macb")),
        ("reg", be32(0xC0, 0x40100000, 0x4000)),
        ("interrupt-parent", be32(1)), ("interrupts", be32(6, 4)),
    ], [])
    gpio_props = [
        ("compatible", strings("raspberrypi,rp1-gpio")),
        ("reg", be32(0xC0, 0x400D0000, 0xC000, 0xC0, 0x400E0000, 0xC000, 0xC0, 0x400F0000, 0xC000)),
        ("phandle", be32(2)), ("gpio-controller", b""), ("#gpio-cells", be32(2)),
        ("interrupt-parent", be32(1)), ("interrupts", be32(0, 4, 1, 4, 2, 4)),
    ]
    rp1_gpio = node("gpio@c0400d0000", gpio_props, [])
    pwm_gpio = node("gpio@c0400d0000", gpio_props + [
        ("athrill,alternate-gpios", be32(3, 2, 0)),
        ("athrill,alternate-pins", be32(18, 3)),
    ], [])
    rp1_pwm = node("pwm@c040098000", [
        ("compatible", strings("raspberrypi,rp1-pwm")),
        ("reg", be32(0xC0, 0x40098000, 0x1000)),
        ("clock-frequency", be32(50000000)),
        ("phandle", be32(3)), ("gpio-controller", b""), ("#gpio-cells", be32(2)),
    ], [])
    high = node("high", [("compatible", strings("athrill,gpio-high")), ("gpios", be32(2, 12, 0))], [])

    def mip(phandle: int, count: int) -> bytes:
        return board([node("gic", [
            ("compatible", strings("arm,gic-v3")), ("phandle", be32(9)),
            ("athrill,structural", b""),
            ("#interrupt-cells", be32(count)), ("interrupt-controller", b""),
        ], []), device("mip@1000", 0x1000, 0xC0, compatible="brcm,bcm2712-mip",
                       extra=[("msi-ranges", be32(phandle, 0, 100, 1, 2))])])

    eeprom = node("eeprom@50", [("compatible", strings("microchip,24lc64")), ("reg", be32(0x50))], [])
    dw_i2c = node("i2c@1000", [
        ("compatible", strings("snps,designware-i2c")), ("reg", be32(0x1000, 0x100)),
        ("#address-cells", be32(1)), ("#size-cells", be32(0)),
        ("interrupt-parent", be32(1)), ("interrupts", be32(7)),
    ], [eeprom])

    gpio_out = node("gpio@2000", [
        ("compatible", strings("brcm,bcm2835-gpio")), ("reg", be32(0x2000, 0x100)),
        ("phandle", be32(2)), ("gpio-controller", b""), ("#gpio-cells", be32(2)),
    ], [])
    lights = node("lights", [
        ("compatible", strings("athrill,raspimouse-light-sensors")), ("phandle", be32(3)),
        ("led-gpios", be32(2, 1, 0, 2, 2, 0, 2, 3, 0, 2, 4, 0)),
        ("athrill,ambient-microvolt", be32(0x123 * 1000, 0x456 * 1000, 0x789 * 1000, 0xABC * 1000)),
        ("athrill,reflection-microvolt", be32(0, 0, 0, 0)),
    ], [])
    adc = node("adc@0", [
        ("compatible", strings("microchip,mcp3204")), ("reg", be32(0)),
        ("spi-max-frequency", be32(1000000)),
        ("value-source", be32(3)), ("athrill,vref-microvolt", be32(4096000)),
    ], [])
    dw_ssi = node("spi@1000", [
        ("compatible", strings("snps,dw-apb-ssi")), ("reg", be32(0x1000, 0x100)),
        ("#address-cells", be32(1)), ("#size-cells", be32(0)),
        ("interrupt-parent", be32(1)), ("interrupts", be32(7)), ("cs-gpios", be32(2, 0, 1)),
    ], [adc])

    rp1_dma = node("dma@c040188000", [
        ("compatible", strings("snps,axi-dma-1.01a")), ("reg", be32(0xC0, 0x40188000, 0x1000)),
        ("phandle", be32(4)), ("#dma-cells", be32(1)), ("dma-channels", be32(2)),
        ("interrupt-parent", be32(1)), ("interrupts", be32(17, 4)),
    ], [])
    rp1_spi = node("spi@c040050000", [
        ("compatible", strings("snps,dw-apb-ssi")), ("reg", be32(0xC0, 0x40050000, 0x100)),
        ("#address-cells", be32(1)), ("#size-cells", be32(0)),
        ("interrupt-parent", be32(1)), ("interrupts", be32(7, 4)), ("cs-gpios", be32(2, 0, 1)),
        ("dmas", be32(4, 7, 4, 8)), ("dma-names", strings("tx", "rx")),
    ], [adc])

    blobs = {
        "rp1-ssi-dma.dtb": rp1_board([rp1_gpio, rp1_dma, rp1_spi], [lights]),
        "dw-ssi.dtb": board([provider("intc", 1, "#interrupt-cells", 1), gpio_out, lights, dw_ssi]),
        "dw-i2c.dtb": board([provider("intc", 1, "#interrupt-cells", 1), dw_i2c]),
        "pci-ranges.dtb": pci_ranges,
        "bad-three-cells.dtb": board([node("bus", [("#address-cells", be32(3))], [])]),
        "bad-four-cells.dtb": board([node("pci", [pci[0], ("#address-cells", be32(4))], [])]),
        "pcie-rp1.dtb": board([root]),
        "rp1-uart.dtb": rp1_uart(),
        "rp1-gem.dtb": rp1_board([rp1_gem], []),
        "rp1-pwm.dtb": rp1_board([pwm_gpio, rp1_pwm], []),
        "rp1-gpio.dtb": rp1_board([rp1_gpio], [high]),
        "rp1-outside.dtb": rp1_uart(outside=True),
        "rp1-bad-irq.dtb": rp1_uart(vector=61),
        "rp1-bad-provider.dtb": rp1_uart(parent=2),
        "mip.dtb": mip(9, 3),
        "mip-unknown.dtb": mip(7, 3),
        "mip-wrong-cells.dtb": mip(9, 2),
        "valid.dtb": board([clock("clock", 1),
                            device("device@1000", 0x1000, 0x100, 1)]),
        "order.dtb": board([clock("clock", 1),
                            device("device@3000", 0x3000, 0x100, 1),
                            device("device@2000", 0x2000, 0x100, 1)]),
        "resources.dtb": board([
            provider("intc", 2, "#interrupt-cells", 1),
            provider("gpio", 3, "#gpio-cells", 2),
            provider("dma", 4, "#dma-cells", 1), resources,
        ]),
        "wiring.dtb": wiring,
        "fram.dtb": fram,
        "barometer.dtb": barometer,
        "magnetometer.dtb": magnetometer,
        "bmm150.dtb": bmm150,
        "gps.dtb": gps,
        "imu.dtb": imu,
        "adis16470.dtb": adis16470,
        "icp201xx.dtb": icp201xx,
        "gpio.dtb": gpio,
        "exti.dtb": exti,
        "stm32-pins.dtb": stm32_pins,
        "runtime-isolation.dtb": runtime_isolation,
        "timer-pwm.dtb": timer_pwm,
        "pwm-beeper.dtb": board(beeper_devices + [
            node("beeper", beeper + [("enable-gpios", be32(3, 111, 0))], [])]),
        "pwm-beeper-low.dtb": board(beeper_devices + [
            node("beeper", beeper + [("enable-gpios", be32(3, 111, 1))], [])]),
        "pwm-beeper-plain.dtb": board(beeper_devices + [node("beeper", beeper, [])]),
        "pwm-beeper-timer.dtb": board(timer_devices + [node("beeper", [
            ("compatible", strings("pwm-beeper")), ("pwms", be32(5, 1, 20_000_000, 0)),
        ], [])]),
        "timer-h7-pwm.dtb": timer_h7_pwm,
        "tick-skip-runtime.dtb": tick_skip_runtime,
        "tick-skip-contract.dtb": tick_skip_contract,
        "sensor-host-no-wiring.dtb": sensor_host_no_wiring,
        "sensor-host-direct-wiring.dtb": sensor_host_direct_wiring,
        "sensor-host-missing-plugin.dtb": sensor_host_missing_plugin,
        "tick-skip-pwm.dtb": tick_skip_pwm,
        "tick-skip-dshot.dtb": tick_skip_dshot,
        "esc-fault-bypass.dtb": esc_fault_bypass,
        "esc-fault-none.dtb": esc_fault_none,
        "esc-fault-plugin.dtb": esc_fault_plugin,
        "esc-fault-missing.dtb": esc_fault_missing,
        "esc-fault-not-fault.dtb": esc_fault_not_fault,
        "overlap.dtb": board([clock("clock", 1),
                              device("device@1000", 0x1000, 0x100, 1),
                              device("device@1080", 0x1080, 0x100, 1)]),
        "missing-provider.dtb": board([
            device("device@1000", 0x1000, 0x100, 99)]),
        "disabled-provider.dtb": board([
            provider("clock", 1, "#clock-cells", 0, disabled=True),
            device("device@1000", 0x1000, 0x100, 1)]),
        "duplicate-phandle.dtb": board([clock("clock-a", 1),
                                         clock("clock-b", 1)]),
        "cycle.dtb": board([clock("clock-a", 1, 2),
                            clock("clock-b", 2, 1)]),
        "duplicate-spi.dtb": board([
            bus_controller("spi", 0x2000,
                           [peripheral("a@0", 0, spi=True),
                            peripheral("b@0", 0, spi=True)])]),
        "duplicate-i2c.dtb": board([
            bus_controller("i2c", 0x3000,
                           [peripheral("a@e", 0x0E),
                            peripheral("b@e", 0x0E)])]),
        "bad-reg.dtb": board([node("device@1000", [
            ("compatible", strings("athrill,test-mmio")),
            ("reg", be32(0x1000)),
        ], [])]),
        "overflow-reg.dtb": overflow_reg,
        "overflow-ranges.dtb": overflow_ranges,
        # ABI 1.14 request lines (tests/test_dma_request.c): a requester
        # whose "tx" reaches the DMAMUX (request 37), a model master
        # directly (stream 3, channel 4) and a target DMA; its "rx" is
        # DMAMUX request 38. The DMAMUX feeds masters 7 and 8 (8 each).
        "dma-request.dtb": board([
            provider("intc", 2, "#interrupt-cells", 1),
            provider("dma", 4, "#dma-cells", 1),
            node("dmamux@40020800", [
                ("compatible", strings("st,stm32-dmamux")),
                ("reg", be32(0x40020800, 0x400)),
                ("#dma-cells", be32(3)), ("phandle", be32(6)),
                ("interrupt-parent", be32(2)), ("interrupts", be32(102)),
                ("dma-channels", be32(16)), ("dma-masters", be32(7, 8)),
            ], []),
            device("dma@5000", 0x5000, 0x100, compatible="vendor,dma-master",
                   extra=[("#dma-cells", be32(4)), ("phandle", be32(7)),
                          ("dma-requests", be32(8))]),
            device("dma@5100", 0x5100, 0x100, compatible="vendor,dma-master",
                   extra=[("#dma-cells", be32(4)), ("phandle", be32(8)),
                          ("dma-requests", be32(8))]),
            device("dma@5200", 0x5200, 0x100, compatible="vendor,dma-stream",
                   extra=[("#dma-cells", be32(1)), ("phandle", be32(9))]),
            device("device@6000", 0x6000, 0x100,
                   compatible="vendor,dma-requester",
                   extra=[("dmas", be32(6, 0, 37, 0, 7, 3, 4, 0, 0, 4, 9,
                                        6, 0, 38, 0, 9, 5, 7, 1, 0, 0, 0, 4, 12,
                                        9, 6, 9, 5, 9, 5)),
                          ("dma-names", strings("tx", "tx", "tx", "rx", "io", "legacy",
                                                "target", "wrong", "both", "both"))]),
        ]),
        # ABI 1.28 scans (tests/test_range_scan.c): the first reader names
        # a source that comes later, the second a node without scans.
        "range-scan.dtb": board([
            device("device@1000", 0x1000, 0x100,
                   compatible="vendor,range-reader",
                   extra=[("value-source", be32(9)), ("phandle", be32(8))]),
            device("device@2000", 0x2000, 0x100,
                   compatible="vendor,range-reader",
                   extra=[("value-source", be32(8))]),
            device("device@3000", 0x3000, 0x100,
                   compatible="vendor,range-source",
                   extra=[("phandle", be32(9))]),
        ]),
        "two-screens.dtb": board([
            device("mailbox@3f00b880", 0x3f00b880, 0x40, compatible="brcm,bcm2835-mbox",
                   extra=[("athrill,framebuffer-memory", be32(0x100000, 4096))]),
            node("display", [("compatible", strings("sitronix,st7586s"))], []),
        ]),
        "screen-input.dtb": board([
            provider("intc", 2, "#interrupt-cells", 1),
            device("mailbox@3f00b880", 0x3f00b880, 0x40, compatible="brcm,bcm2835-mbox",
                   extra=[("interrupt-parent", be32(2)), ("interrupts", be32(1)),
                          ("athrill,framebuffer-memory", be32(0x100000, 4096)),
                          ("athrill,framebuffer-size", be32(5, 3)),
                          ("athrill,screen-input", be32(3))]),
            device("usb@3f980000", 0x3f980000, 0x10000, compatible="brcm,bcm2835-usb",
                   extra=[("interrupt-parent", be32(2)), ("interrupts", be32(9)),
                          ("phandle", be32(3)), ("athrill,usb-input", b"")]),
        ]),
        "plugin.dtb": board([clock("clock", 1),
                             device("device@1000", 0x1000, 0x100, 1,
                                    "vendor,plugin")]),
        "state.dtb": board([
            provider("intc", 2, "#interrupt-cells", 1),
            provider("gpio@40020000", 3, "#gpio-cells", 2),
            node("high", [("compatible", strings("athrill,gpio-high")),
                          ("gpios", be32(3, 4, 0))], []),
            device("uart@9000000", 0x9000000, 0x1000, compatible="arm,pl011",
                   extra=[("interrupt-parent", be32(2)), ("interrupts", be32(3))]),
        ]),
    }
    clocks = (80_000_000, 17_500_000, 40_000_000)
    uart0 = (512, 256)
    for name, frequencies, size, channel, irq, limits in [
        ("uart", clocks, 0x84, be32(2), be32(7), uart0),
        ("plain", clocks, 0x84, None, None, (384, 128)),
        ("short", clocks, 0x80, None, None, uart0),
        ("missing", None, 0x84, None, None, uart0),
        ("two", clocks[:2], 0x84, None, None, uart0),
        ("four", (*clocks, 1), 0x84, None, None, uart0),
        ("zero-apb", (0, *clocks[1:]), 0x84, None, None, uart0),
        ("zero-fast", (clocks[0], 0, clocks[2]), 0x84, None, None, uart0),
        ("zero-xtal", (*clocks[:2], 0), 0x84, None, None, uart0),
        ("channel", clocks, 0x84, be32(0, 1), None, uart0),
        ("irq", clocks, 0x84, None, b"", uart0),
        ("missing-limits", clocks, 0x84, None, None, None),
        ("one-limit", clocks, 0x84, None, None, (128,)),
        ("three-limits", clocks, 0x84, None, None, (128, 128, 128)),
        ("zero-tx", clocks, 0x84, None, None, (0, 128)),
        ("zero-rx", clocks, 0x84, None, None, (128, 0)),
        ("unaligned-tx", clocks, 0x84, None, None, (129, 128)),
        ("unaligned-rx", clocks, 0x84, None, None, (128, 129)),
        ("large-tx", clocks, 0x84, None, None, (640, 128)),
        ("large-rx", clocks, 0x84, None, None, (128, 384)),
    ]:
        props = []
        if frequencies is not None:
            props.append(("athrill,clock-frequencies", be32(*frequencies)))
        if limits is not None:
            props.append(("athrill,fifo-limits", be32(*limits)))
        if channel is not None:
            props.append(("athrill,console-channel", channel))
        if irq is not None:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
        blobs[f"esp32c3-{name}.dtb"] = board([
            provider("intc", 2, "#interrupt-cells", 1),
            device("uart@60000000", 0x60000000, size, compatible="espressif,esp32c3-uart",
                   extra=props),
        ])
    windows = be32(0x60002000, 0x400, 0x60003000, 0x400, 0x600c4000, 0x400, 0x600c5000, 0x200)
    flash = {"reg": windows, "size": be32(0x40000), "jedec-id": be32(0xc8, 0x40, 0x12),
             "athrill,window": be32(0x42000000), "athrill,flash": strings("main")}
    for name, changes in [
        ("main", {}), ("plain", {"athrill,flash": None}),
        ("min", {"size": be32(0x10000)}), ("max", {"size": be32(0x1000000)}),
        ("missing-reg", {"reg": windows[:-8]}), ("short-reg", {"reg": windows[:4] + be32(0x3fc) + windows[8:]}),
        ("short-table", {"reg": windows[:-4] + be32(0x1fc)}),
        ("extra-reg", {"reg": windows + be32(0x600c6000, 4)}),
        ("missing-size", {"size": None}), ("two-sizes", {"size": be32(0x40000, 1)}),
        ("small", {"size": be32(0x8000)}), ("large", {"size": be32(0x2000000)}),
        ("odd", {"size": be32(0x30000)}), ("missing-id", {"jedec-id": None}),
        ("short-id", {"jedec-id": be32(1, 2)}), ("long-id", {"jedec-id": be32(1, 2, 3, 4)}),
        ("wide-id", {"jedec-id": be32(1, 256, 3)}), ("missing-window", {"athrill,window": None}),
        ("unaligned", {"athrill,window": be32(0x42001000)}),
        ("overflow", {"athrill,window": be32(0xffff0000)}),
        ("empty", {"athrill,flash": strings("")}), ("long", {"athrill,flash": strings("a" * 17)}),
        ("bad-char", {"athrill,flash": strings("a-b")}), ("two-names", {"athrill,flash": strings("a", "b")}),
        ("unterminated", {"athrill,flash": b"main"}),
    ]:
        props = [("compatible", strings("espressif,esp32c3-flash"))]
        props.extend((key, value) for key, value in {**flash, **changes}.items() if value is not None)
        blobs[f"esp32c3-flash-{name}.dtb"] = board([node("flash-controller@60002000", props, [])])
    clocks = be32(80000000, 40000000, 136000, 68359, 0)
    for name, size, frequency, irq, boot in [
        ("plain", 0x100, clocks, None, None), ("boot", 0x1000, clocks, be32(7, 8), b""),
        ("lines", 0x1000, clocks, be32(7, 8), None), ("short", 0xfc, clocks, None, None),
        ("missing", 0x100, None, None, None), ("four", 0x100, clocks[:-4], None, None),
        ("six", 0x100, clocks + be32(1), None, None), ("apb", 0x100, be32(0) + clocks[4:], None, None),
        ("xtal", 0x100, clocks[:4] + be32(0) + clocks[8:], None, None),
        ("irq", 0x100, clocks, be32(7), None), ("extra", 0x100, clocks, be32(7, 8, 9), None),
        ("flag", 0x100, clocks, None, be32(1)),
    ]:
        props = []
        if frequency is not None:
            props.append(("athrill,clock-frequencies", frequency))
        if boot is not None:
            props.append(("athrill,flash-boot-protection", boot))
        if irq is not None:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
        blobs[f"esp32c3-timg-{name}.dtb"] = board([
            provider("intc", 2, "#interrupt-cells", 1),
            device("timer@6001f000", 0x6001f000, size, compatible="espressif,esp32c3-timg", extra=props),
        ])
    rtc_clocks = be32(136000, 0, 68359)
    rtc = [("phandle", be32(3)), ("athrill,clock-frequencies", rtc_clocks)]
    lines = [("interrupt-parent", be32(2)), ("interrupts", be32(27))]
    link = [("athrill,reset-controller", be32(3))]
    causes = [("athrill,reset-causes", be32(11, 7))]
    for name, size, props, group in [
        ("plain", 0x200, rtc, None), ("lines", 0x800, rtc + lines, None),
        ("short", 0x1fc, rtc, None), ("missing", 0x200, [], None),
        ("two", 0x200, [("athrill,clock-frequencies", rtc_clocks[:-4])], None),
        ("irq", 0x200, rtc + lines[:1] + [("interrupts", be32(27, 28))], None),
        ("linked", 0x800, rtc + lines, link + causes),
        ("standalone", 0x800, rtc, []),
        ("disabled", 0x800, rtc + [("status", strings("disabled"))], link + causes),
        ("absent", 0x800, rtc, [("athrill,reset-controller", be32(4))] + causes),
        ("wrong", 0x800, rtc, [("athrill,reset-controller", be32(2))] + causes),
        ("cells", 0x800, rtc, [("athrill,reset-controller", be32(3, 4))] + causes),
        ("no-causes", 0x800, rtc, link), ("no-link", 0x800, rtc, causes),
        ("one-cause", 0x800, rtc, link + [("athrill,reset-causes", be32(11))]),
    ]:
        nodes = [provider("intc", 2, "#interrupt-cells", 1)]
        if group is not None:
            second = link + [("athrill,reset-causes", be32(17, 8))] if group else []
            for index, codes in enumerate([group, second]):
                address = 0x6001f000 + index * 0x1000
                nodes.append(device(f"timer@{address:x}", address, 0x1000, compatible="espressif,esp32c3-timg",
                                    extra=[("athrill,clock-frequencies", clocks)] + codes))
        nodes.append(device("rtc-cntl@60008000", 0x60008000, size, compatible="espressif,esp32c3-rtc-cntl",
                            extra=props))
        blobs[f"esp32c3-rtc-cntl-{name}.dtb"] = board(nodes)

    for name, clocks in [
        ("normal", [40000000, 17500000]), ("other", [24000000, 16000000]),
        ("missing", []), ("short", [40000000]), ("zero-xtal", [0, 17500000]),
        ("zero-rc", [40000000, 0]), ("long", [40000000, 17500000, 1]),
    ]:
        props = [("compatible", strings("espressif,esp32c3-system")),
                 ("reg", be32(0x600c0000, 0x28, 0x600c0038, 0xfc8))]
        if clocks:
            props.append(("athrill,clock-frequencies", be32(*clocks)))
        blobs[f"esp32c3-system-{name}.dtb"] = board([node("system@600c0000", props, [])])
    for name, size, frequency, irq in [
        ("plain", 0x100, be32(16000000), None), ("lines", 0x1000, be32(16000000), be32(7, 8, 9)),
        ("short", 0xfc, be32(16000000), None), ("missing", 0x100, None, None),
        ("zero", 0x100, be32(0), None), ("two", 0x100, be32(1, 2), None),
        ("irq", 0x100, be32(16000000), be32(7, 8)),
    ]:
        props = []
        if frequency is not None:
            props.append(("clock-frequency", frequency))
        if irq is not None:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
        blobs[f"esp32c3-systimer-{name}.dtb"] = board([
            provider("intc", 2, "#interrupt-cells", 1),
            device("timer@60023000", 0x60023000, size, compatible="espressif,esp32c3-systimer", extra=props),
        ])
    source = device("gpio@50000000", 0x50000000, 0x100, compatible="brcm,bcm2835-gpio",
                    extra=[("phandle", be32(3)), ("gpio-controller", b""), ("#gpio-cells", be32(2))])
    button = node("gpio-keys", [("compatible", strings("gpio-keys"))], [
        node("button", [("label", strings("boot")), ("linux,code", be32(28)),
                        ("gpios", be32(1, 9, 1))], []),
    ])
    lines = be32(3, 0, 0)
    for name, chip, sizes, irq, numbers, gpios in [
        ("c3", "c3", (0x1000, 0x100), (7,), None, None),
        ("button", "c3", (0x1000, 0x100), (7,), None, None),
        ("s3", "s3", (0x1000, 0x100), (7, 8), be32(255), lines),
        ("s3-cpu", "s3", (0x1000, 0x100), (7,), None, None),
        ("signals", "c3", (0x1000, 0x100), (7,), be32(45, 127), lines + be32(3, 1, 0)),
        ("limit", "c3", (0x1000, 0x100), (7,), be32(*range(32)), lines * 32),
        ("short", "c3", (0xffc, 0x100), (7,), None, None),
        ("long", "c3", (0x1000, 0x104), (7,), None, None),
        ("missing", "c3", (0x1000,), (7,), None, None),
        ("cells", "c3", (0x1000, 0x100), (7,), None, None),
        ("no-irq", "c3", (0x1000, 0x100), (), None, None),
        ("extra-irq", "c3", (0x1000, 0x100), (7, 8), None, None),
        ("numbers", "c3", (0x1000, 0x100), (7,), be32(1), None),
        ("lines", "c3", (0x1000, 0x100), (7,), None, lines),
        ("few-lines", "c3", (0x1000, 0x100), (7,), be32(1, 2), lines),
        ("many-lines", "c3", (0x1000, 0x100), (7,), be32(1), lines * 2),
        ("duplicate", "c3", (0x1000, 0x100), (7,), be32(1, 1), lines * 2),
        ("large-c3", "c3", (0x1000, 0x100), (7,), be32(128), lines),
        ("large-s3", "s3", (0x1000, 0x100), (7, 8), be32(256), lines),
        ("many", "c3", (0x1000, 0x100), (7,), be32(*range(33)), lines * 33),
        ("bad-size", "c3", (0x1000, 0x100), (7,), b"\x01", lines),
        ("bad-line", "c3", (0x1000, 0x100), (7,), be32(1), be32(3, 0)),
    ]:
        reg = b"".join(be32(0x60004000 + i * 0x1000, size) for i, size in enumerate(sizes))
        props = [("compatible", strings(f"espressif,esp32{chip}-gpio")), ("reg", reg),
                 ("phandle", be32(1)), ("gpio-controller", b""), ("#gpio-cells", be32(1 if name == "cells" else 2))]
        if irq:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", be32(*irq))])
        if numbers is not None:
            props.append(("athrill,output-signals", numbers))
        if gpios is not None:
            props.append(("athrill,output-gpios", gpios))
        children = [provider("intc", 2, "#interrupt-cells", 1), node("gpio@60004000", props, [])]
        if gpios is not None:
            children.append(source)
        if name == "button":
            children.append(button)
        blobs[f"esp32-gpio-{name}.dtb"] = board(children)
    for chip, size, count in [("c3", 0x400, 3), ("s3", 0x410, 10)]:
        irq = be32(*range(1, count + 1))
        clocks = be32(80000000)
        cells = be32(1)
        for name, window, frequency, dma_cells, lines in [
            ("full", size, clocks, cells, irq), ("plain", 0x1000, clocks, cells, None),
            ("short", size - 4, clocks, cells, irq), ("missing", size, None, cells, irq),
            ("zero", size, be32(0), cells, irq), ("two", size, clocks * 2, cells, irq),
            ("no-cells", size, clocks, None, irq), ("cells", size, clocks, be32(2), irq),
            ("few", size, clocks, cells, irq[:-4]), ("extra", size, clocks, cells, irq + be32(11)),
            ("empty", size, clocks, cells, b""), ("bad-irq", size, clocks, cells, irq + b"\x00"),
        ]:
            props = [("phandle", be32(1))]
            if frequency is not None:
                props.append(("athrill,clock-frequencies", frequency))
            if dma_cells is not None:
                props.append(("#dma-cells", dma_cells))
            if lines is not None:
                props.extend([("interrupt-parent", be32(2)), ("interrupts", lines)])
            children = [provider("intc", 2, "#interrupt-cells", 1),
                        device("dma@6003f000", 0x6003f000, window,
                               compatible=f"espressif,esp32{chip}-gdma", extra=props)]
            if name in ("full", "plain"):
                children.append(device("device@6000", 0x6000, 0x100, compatible="vendor,dma-requester",
                                       extra=[("dmas", be32(1, 0, 1, 0)), ("dma-names", strings("tx", "rx"))]))
            blobs[f"esp32-gdma-{chip}-{name}.dtb"] = board(children)
    lights = node("lights", [
        ("compatible", strings("athrill,raspimouse-light-sensors")),
        ("phandle", be32(4)), ("#io-channel-cells", be32(1)),
        ("led-gpios", b"".join(be32(3, i, 0) for i in range(4))),
        ("athrill,ambient-microvolt", be32(275000, 550000, 825000, 1100000)),
        ("athrill,reflection-microvolt", be32(275000, 0, 0, 0)),
    ], [])
    for chip in ("c3", "s3"):
        clocks = be32(40000000, 80000000)
        for name, address, window, freq, irq in [
            ("plain", 0x60024000, 0x1000, clocks, None),
            ("full", 0x60024000, 0x100, clocks, be32(7)),
            ("short", 0x60024000, 0xfc, clocks, None),
            ("unaligned", 0x60024001, 0x100, clocks, None),
            ("extra-reg", 0x60024000, 0x100, clocks, None),
            ("missing", 0x60024000, 0x100, None, None),
            ("one", 0x60024000, 0x100, clocks[:4], None),
            ("three", 0x60024000, 0x100, clocks + be32(1), None),
            ("zero-xtal", 0x60024000, 0x100, be32(0, 80000000), None),
            ("zero-pll", 0x60024000, 0x100, be32(40000000, 0), None),
            ("extra-irq", 0x60024000, 0x100, clocks, be32(7, 8)),
            ("empty-irq", 0x60024000, 0x100, clocks, b""),
            ("bad-cs", 0x60024000, 0x100, clocks, None),
            ("bad-dma", 0x60024000, 0x100, clocks, None),
            ("unnamed", 0x60024000, 0x100, clocks, None),
            ("duplicate", 0x60024000, 0x100, clocks, None),
            ("unknown", 0x60024000, 0x100, clocks, None),
        ]:
            reg = be32(address, window)
            if name == "extra-reg":
                reg += be32(0x60025000, 0x100)
            props = [("compatible", strings(f"espressif,esp32{chip}-spi")), ("reg", reg),
                     ("#address-cells", be32(1)), ("#size-cells", be32(0))]
            if freq is not None:
                props.append(("athrill,clock-frequencies", freq))
            children = [provider("intc", 2, "#interrupt-cells", 1)]
            if irq is not None:
                props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
            chips = []
            if name in ("full", "bad-cs"):
                chips.append(node("fram@1", [
                    ("compatible", strings("ramtron,fm25v02a")), ("reg", be32(1 if name == "full" else 6)),
                    ("spi-max-frequency", be32(20000000)), ("size", be32(32768)),
                ], []))
            if name == "full":
                children.extend([node("gpio@60004000", [
                    ("compatible", strings(f"espressif,esp32{chip}-gpio")),
                    ("reg", be32(0x60004000, 0x1000, 0x60005000, 0x100)),
                    ("phandle", be32(3)), ("gpio-controller", b""), ("#gpio-cells", be32(2)),
                    ("interrupt-parent", be32(2)), ("interrupts", be32(8)),
                ], []), lights])
                props.append(("cs-gpios", be32(3, 9, 1)))
                chips.append(node("adc@0", [
                    ("compatible", strings("microchip,mcp3204")), ("reg", be32(0)),
                    ("spi-max-frequency", be32(1000000)), ("value-source", be32(4)),
                    ("athrill,vref-microvolt", be32(2200000)),
                ], []))
            if name in ("full", "bad-dma", "unnamed", "duplicate", "unknown"):
                children.append(device("dma@6003f000", 0x6003f000, 0x410,
                                       compatible=f"espressif,esp32{chip}-gdma", extra=[
                                           ("phandle", be32(1)), ("#dma-cells", be32(1)),
                                           ("athrill,clock-frequencies", be32(80000000)),
                                       ]))
                props.append(("dmas", be32(1, 0, 1, 0)))
                names = {"full": ("tx", "rx"), "bad-dma": ("tx",), "duplicate": ("tx", "tx"),
                         "unknown": ("rx", "other")}
                if name in names:
                    props.append(("dma-names", strings(*names[name])))
            children.append(node("spi@60024000", props, chips))
            blobs[f"esp32-spi-{chip}-{name}.dtb"] = board(children)
    apb = be32(80000000, 240000000)
    rtc = be32(17500000)
    first = be32(4, 0, 0, 4, 1)
    for name, chip, size, freq, irq, inputs in [
        ("c3", "c3", 0x400, apb, be32(7), first + be32(0, 4, 9, 4, 2)),
        ("plain", "c3", 0x1000, apb, None, None),
        ("s3", "s3", 0x40, rtc, None, first + be32(*([0] * 16), 4, 3)),
        ("short", "c3", 0x3fc, apb, None, None),
        ("short-s3", "s3", 0x3c, rtc, None, None),
        ("long-s3", "s3", 0x44, rtc, None, None),
        ("no-reg", "c3", None, apb, None, None),
        ("extra-reg", "c3", 0x400, apb, None, None),
        ("unaligned", "s3", 0x40, rtc, None, None),
        ("missing", "c3", 0x400, None, None, None),
        ("one", "c3", 0x400, rtc, None, None),
        ("two", "s3", 0x40, apb, None, None),
        ("zero-apb", "c3", 0x400, be32(0, 240000000), None, None),
        ("zero-pll", "c3", 0x400, be32(80000000, 0), None, None),
        ("zero-rtc", "s3", 0x40, be32(0), None, None),
        ("empty-irq", "c3", 0x400, apb, b"", None),
        ("extra-irq", "c3", 0x400, apb, be32(7, 8), None),
        ("s3-irq", "s3", 0x40, rtc, be32(7), None),
        ("extra-input", "c3", 0x400, apb, None, be32(*([0] * 7))),
        ("extra-input-s3", "s3", 0x40, rtc, None, be32(*([0] * 21))),
        ("bad-input", "c3", 0x400, apb, None, be32(4)),
        ("unknown-input", "s3", 0x40, rtc, None, be32(5, 0)),
        ("scale", "c3", 0x400, apb, None, None), ("scale-short", "c3", 0x400, apb, None, None),
        ("scale-zero", "s3", 0x40, rtc, None, None),
    ]:
        compatible = "espressif,esp32c3-saradc" if chip == "c3" else "espressif,esp32s3-sens-adc"
        props = [("compatible", strings(compatible))]
        if size is not None:
            reg = be32(0x60040001 if name == "unaligned" else 0x60040000, size)
            if name == "extra-reg":
                reg += be32(0x60041000, 0x400)
            props.append(("reg", reg))
        if freq is not None:
            props.append(("athrill,clock-frequencies", freq))
        if irq is not None:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
        scale = {"scale": be32(550000, 1, 2, 3), "scale-short": be32(1, 2, 3), "scale-zero": be32(1, 2, 0, 3)}.get(name)
        if scale is not None:
            props.append(("athrill,full-scale-microvolt", scale))
        if inputs is not None:
            props.append(("io-channels", inputs))
        children = [provider("intc", 2, "#interrupt-cells", 1), node("adc@60040000", props, [])]
        if inputs is not None:
            children.extend([source, lights])
        blobs[f"esp32-adc-{name}.dtb"] = board(children)
    clocks = be32(80000000, 17500000, 40000000)
    for name, chip, size, freq, irq, gpio, pwm in [
        ("c3", "c3", 0x100, clocks, be32(7), 2, 3),
        ("s3", "s3", 0x1000, clocks, be32(7), 2, 3),
        ("plain", "c3", 0x100, clocks, None, 2, 3),
        ("consumers", "s3", 0x100, clocks, None, 2, 3),
        ("short", "c3", 0xfc, clocks, None, 2, 3),
        ("no-reg", "c3", None, clocks, None, 2, 3),
        ("missing", "c3", 0x100, None, None, 2, 3),
        ("two", "c3", 0x100, clocks[:8], None, 2, 3),
        ("four", "c3", 0x100, clocks + be32(1), None, 2, 3),
        ("zero", "s3", 0x100, be32(80000000, 0, 40000000), None, 2, 3),
        ("gpio", "c3", 0x100, clocks, None, 1, 3),
        ("pwm", "s3", 0x100, clocks, None, 2, 2),
        ("empty-irq", "c3", 0x100, clocks, b"", 2, 3),
        ("extra-irq", "s3", 0x100, clocks, be32(7, 8), 2, 3),
    ]:
        props = [("compatible", strings(f"espressif,esp32{chip}-ledc")), ("phandle", be32(3)),
                 ("gpio-controller", b""), ("#gpio-cells", be32(gpio)), ("#pwm-cells", be32(pwm))]
        if size is not None:
            props.append(("reg", be32(0x60019000, size)))
        if freq is not None:
            props.append(("athrill,clock-frequencies", freq))
        if irq is not None:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
        children = [provider("intc", 2, "#interrupt-cells", 1), node("ledc@60019000", props, [])]
        if name in ("c3", "s3"):
            last = 5 if chip == "c3" else 7
            children.append(node("gpio@60004000", [
                ("compatible", strings(f"espressif,esp32{chip}-gpio")),
                ("reg", be32(0x60004000, 0x1000, 0x60005000, 0x100)),
                ("phandle", be32(1)), ("gpio-controller", b""), ("#gpio-cells", be32(2)),
                ("interrupt-parent", be32(2)), ("interrupts", be32(8)),
                ("athrill,output-signals", be32(45)), ("athrill,output-gpios", be32(3, last, 0)),
            ], []))
        if name == "consumers":
            children.extend([
                node("beeper", [("compatible", strings("pwm-beeper")), ("pwms", be32(3, 0, 200000, 0))], []),
                node("pwm-actuator-map", [
                    ("compatible", strings("athrill,pwm-actuator-map")),
                    ("pwms", be32(3, 1, 20000000, 0)), ("pwm-names", strings("FMU_CH1")),
                ], []),
            ])
        blobs[f"esp32-ledc-{name}.dtb"] = board(children)
    clocks = be32(40000000, 17500000)
    for name, size, frequencies, irq in [
        ("c3", 0x200, clocks, be32(7)), ("s3", 0x1000, clocks, be32(7)),
        ("plain", 0x200, clocks, None), ("short", 0x1fc, clocks, None),
        ("no-reg", None, clocks, None), ("missing", 0x200, None, None),
        ("one", 0x200, clocks[:4], None), ("three", 0x200, clocks + be32(1), None),
        ("zero-xtal", 0x200, be32(0, 17500000), None), ("zero-fast", 0x200, be32(40000000, 0), None),
        ("empty-irq", 0x200, clocks, b""), ("extra-irq", 0x200, clocks, be32(7, 8)),
    ]:
        compatible = strings("espressif,esp32c3-i2c")
        if name == "s3":
            compatible = strings("espressif,esp32s3-i2c", "espressif,esp32c3-i2c")
        props = [("compatible", compatible), ("#address-cells", be32(1)), ("#size-cells", be32(0))]
        if size is not None:
            props.append(("reg", be32(0x60013000, size)))
        if frequencies is not None:
            props.append(("athrill,clock-frequencies", frequencies))
        if irq is not None:
            props.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
        chips = [
            node("eeprom@50", [("compatible", strings("microchip,24lc64")), ("reg", be32(0x50))], []),
            node("magnetometer@e", [("compatible", strings("isentek,ist8310")), ("reg", be32(0x0e))], []),
        ]
        blobs[f"esp32-i2c-{name}.dtb"] = board([
            provider("intc", 2, "#interrupt-cells", 1), node("i2c@60013000", props, chips),
        ])
    clocks = be32(80000000, 40000000, 136000, 68359, 0)
    uart = ("athrill,clock-frequencies", be32(80000000, 17500000, 40000000))
    for name, base, properties, irq in [
        ("uart-most", 0x60000000, [uart, ("athrill,fifo-limits", be32(1024, 512))], None),
        ("uart-large-tx", 0x60000000, [uart, ("athrill,fifo-limits", be32(1152, 512))], None),
        ("uart-large-rx", 0x60000000, [uart, ("athrill,fifo-limits", be32(1024, 640))], None),
        ("timg-three", 0x6001f000, [("athrill,clock-frequencies", clocks)], be32(7, 8, 9)),
        ("timg-two", 0x6001f000, [("athrill,clock-frequencies", clocks)], be32(7, 8)),
        ("timg-four", 0x6001f000, [("athrill,clock-frequencies", clocks)], be32(6, 7, 8, 9)),
        ("systimer-three", 0x60023000, [("clock-frequency", be32(16000000))], be32(7, 8, 9)),
        ("systimer-two", 0x60023000, [("clock-frequency", be32(16000000))], be32(7, 8)),
    ]:
        kind = name.split("-")[0]
        if irq is not None:
            properties += [("interrupt-parent", be32(2)), ("interrupts", irq)]
        blobs[f"esp32s3-{name}.dtb"] = board([
            provider("intc", 2, "#interrupt-cells", 1),
            device(f"{kind}@{base:x}", base, 0x1000, compatible=f"espressif,esp32s3-{kind}", extra=properties),
        ])
    for name, table, window in [("flash", 0x800, 0x42000000), ("flash-short-table", 0x7fc, 0x42000000),
                                ("flash-overflow", 0x800, 0xfe010000)]:
        values = {**flash, "reg": windows[:-4] + be32(table), "athrill,window": be32(window)}
        blobs[f"esp32s3-{name}.dtb"] = board([
            node("flash-controller@60002000", [("compatible", strings("espressif,esp32s3-flash")), *values.items()], []),
        ])
    for name, size in [("sha", 0x1000), ("sha-min", 0x100), ("sha-short", 0xfc)]:
        blobs[f"esp32c3-{name}.dtb"] = board([
            device("crypto@6003b000", 0x6003b000, size, compatible="espressif,esp32c3-sha"),
        ])
    def serial(name: str, reg: bytes, disabled: bool = False) -> bytes:
        props = [("compatible", strings("athrill,usb-serial")), ("reg", reg), ("athrill,bus", strings("robot"))]
        if disabled:
            props.append(("status", strings("disabled")))
        return node(name, props, [])

    for host, compatible, window in [("xhci", "generic-xhci", 0x1000), ("dwc3", "snps,dwc3", 0xd000)]:
        usb2, usb3 = "athrill,usb2-ports", "athrill,usb3-ports"
        for name, size, irq, extra in [
            ("input", window, be32(9), [("athrill,usb-input", b"")]),
            ("empty", window + 0x1000, be32(9), [(usb2, be32(3)), (usb3, be32(5))]),
            ("short", window - 4, be32(9), []),
            ("no-irq", window, None, []),
            ("two-irqs", window, be32(9, 10), []),
            ("zero", window, be32(9), [(usb2, be32(0)), (usb3, be32(1))]),
            ("many", window, be32(9), [(usb2, be32(8)), (usb3, be32(1))]),
            ("overflow", window, be32(9), [(usb3, be32(0xffffffff))]),
            ("bad-usb2", window, be32(9), [(usb2, be32(1, 2))]),
            ("bad-usb3", window, be32(9), [(usb3, b"")]),
            ("bad-input", window, be32(9), [("athrill,usb-input", be32(1))]),
        ]:
            if irq is not None:
                extra.extend([("interrupt-parent", be32(2)), ("interrupts", irq)])
            blobs[f"{host}-{name}.dtb"] = board([
                provider("intc", 2, "#interrupt-cells", 1),
                device("usb@100000", 0x100000, size, compatible=compatible, extra=extra),
            ])
        props = [("compatible", strings(compatible)), ("reg", be32(0x100000, window)),
                 ("interrupt-parent", be32(2)), ("interrupts", be32(9)),
                 ("#address-cells", be32(1)), ("#size-cells", be32(0)),
                 (usb2, be32(2)), (usb3, be32(1)), ("athrill,usb-input", b"")]
        child = serial("serial@2", be32(2))
        for name, children in [
            ("serial", [child, serial("disabled@2", be32(2), True)]),
            ("serial-zero", [serial("serial@0", be32(0))]),
            ("serial-two-cells", [serial("serial@2", be32(2, 0))]),
            ("serial-duplicate", [child, serial("other@2", be32(2))]),
            ("serial-taken", [serial("serial@1", be32(1))]),
            ("serial-usb3", [serial("serial@3", be32(3))]),
            ("serial-outside", [serial("serial@9", be32(9))]),
        ]:
            blobs[f"{host}-{name}.dtb"] = board([
                provider("intc", 2, "#interrupt-cells", 1),
                node("usb@100000", props, children),
            ])
    blobs["xhci-serial-parent.dtb"] = board([
        node("uart@100000", [("compatible", strings("athrill,test-uart-controller")),
                             ("reg", be32(0x100000, 0x1000)),
                             ("#address-cells", be32(1)), ("#size-cells", be32(0))], [child]),
    ])
    (output / "flash-short.bin").write_bytes(b"\x12\x34\x56")
    (output / "flash-full.bin").write_bytes(b"\x5a" * 0x40000)
    (output / "flash-long.bin").write_bytes(bytes(0x40001))
    for filename, root in blobs.items():
        (output / filename).write_bytes(make_blob(root))

    valid = make_blob(blobs["valid.dtb"])
    (output / "truncated.dtb").write_bytes(valid[:-1])
    malformed = bytearray(valid)
    structure_offset = struct.unpack_from(">I", malformed, 8)[0]
    first_prop = structure_offset + 8
    struct.pack_into(">I", malformed, first_prop + 8, len(STRING_BLOCK) + 4)
    (output / "bad-string-offset.dtb").write_bytes(malformed)


if __name__ == "__main__":
    main()
