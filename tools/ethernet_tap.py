#!/usr/bin/env python3
"""The other end of the cable of Athrill's network card, on Linux:

    ethernet_tap.py <host>:<port> <address>/<prefix> [<command> ...]

Makes a network interface, athrill0, with the address, and joins it by TCP with
Athrill's DEVICE_CONFIG_ETHERNET_TCP_PORT. What the host and the machine in Athrill
send to each other are Ethernet frames, so every protocol works, multicast too.
It tries again until Athrill is there. With a command it ends when that ends.

It needs /dev/net/tun and the right to configure the network. In Docker Desktop:

    docker run --rm --cap-add NET_ADMIN --device /dev/net/tun -v "$PWD/tools:/t:ro" <image> \\
      python3 /t/ethernet_tap.py host.docker.internal:7700 192.168.77.1/24 <command>

Copyright 2026 Hakoniwa Laboratory
SPDX-License-Identifier: MIT
"""
import fcntl
import ipaddress
import os
import socket
import struct
import subprocess
import sys
import threading
import time

NAME = b"athrill0"
TUNSETIFF = 0x400454CA
IFF_TAP = 0x0002
IFF_NO_PI = 0x1000
SIOCSIFFLAGS = 0x8914
SIOCSIFADDR = 0x8916
SIOCSIFNETMASK = 0x891C
IFF_UP = 0x0001
IFF_RUNNING = 0x0040
IFF_MULTICAST = 0x1000
FRAME_MAX = 1518


def open_tap(address):
    tap = os.open("/dev/net/tun", os.O_RDWR)
    fcntl.ioctl(tap, TUNSETIFF, struct.pack("16sH22x", NAME, IFF_TAP | IFF_NO_PI))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for request, ip in ((SIOCSIFADDR, address.ip), (SIOCSIFNETMASK, address.netmask)):
            fcntl.ioctl(s, request, struct.pack("16sHH4s16x", NAME, socket.AF_INET, 0, ip.packed))
        fcntl.ioctl(s, SIOCSIFFLAGS, struct.pack("16sH22x", NAME, IFF_UP | IFF_RUNNING | IFF_MULTICAST | 0x2))
    return tap


class Cable:
    """The TCP connection, or None while there is no Athrill"""
    connection = None


def to_athrill(tap, cable):
    while True:
        frame = os.read(tap, FRAME_MAX)
        connection = cable.connection
        if connection is not None:
            try:
                connection.sendall(struct.pack(">I", len(frame)) + frame)
            except OSError:
                pass			# from_athrill sees it, too


def from_athrill(tap, cable, host, port):
    while True:
        try:
            connection = socket.create_connection((host, port))
        except OSError:
            time.sleep(0.2)
            continue
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        cable.connection = connection
        with connection, connection.makefile("rb") as stream:
            try:
                while True:
                    size = stream.read(4)
                    frame = stream.read(struct.unpack(">I", size)[0]) if len(size) == 4 else b""
                    if not frame:
                        break
                    os.write(tap, frame)
            except OSError:
                pass
        cable.connection = None
        time.sleep(0.2)


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    host, port = sys.argv[1].rsplit(":", 1)
    tap = open_tap(ipaddress.ip_interface(sys.argv[2]))
    cable = Cable()
    threads = [threading.Thread(target=to_athrill, args=(tap, cable), daemon=True),
               threading.Thread(target=from_athrill, args=(tap, cable, host, int(port)), daemon=True)]
    for thread in threads:
        thread.start()
    if len(sys.argv) > 3:
        sys.exit(subprocess.run(sys.argv[3:]).returncode)
    for thread in threads:
        thread.join()


main()
