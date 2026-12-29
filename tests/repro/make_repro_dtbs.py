"""The boards of the reproductions, with the helpers of make_test_dtbs.py. SPDX-License-Identifier: MIT"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from make_test_dtbs import be32, board, device, make_blob, provider  # noqa: E402

INTERRUPT = [("interrupt-parent", be32(2))]
INTC = provider("intc", 2, "#interrupt-cells", 1)
PL011 = device("serial@3f201000", 0x3F201000, 0x200, compatible="arm,pl011",
               extra=INTERRUPT + [("interrupts", be32(57)), ("clock-frequency", be32(48000000))])
AUX = device("serial@3f215000", 0x3F215000, 0x80, compatible="brcm,bcm2835-aux",
             extra=INTERRUPT + [("interrupts", be32(29)), ("clock-frequency", be32(1152000))])
GPIO = device("gpio@3f200000", 0x3F200000, 0xB4, compatible="brcm,bcm2835-gpio",
              extra=INTERRUPT + [("interrupts", be32(49, 50, 51, 52)), ("#gpio-cells", be32(2)), ("phandle", be32(3))])
BOARDS = {
    "repro-gpio.dtb": [INTC, GPIO],
    "repro-aux-pl011.dtb": [INTC, AUX, PL011],
    "repro-pl011-aux.dtb": [INTC, PL011, AUX],
}
for name, nodes in BOARDS.items():
    (pathlib.Path(sys.argv[1]) / name).write_bytes(make_blob(board(nodes)))
