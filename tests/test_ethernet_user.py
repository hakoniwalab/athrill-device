#!/usr/bin/env python3
"""tools/ethernet_user.py with a machine that this test plays on the other end of the cable.

SPDX-License-Identifier: MIT
"""
import ipaddress
import io
import os
import socket
import struct
import subprocess
import sys
import threading
import unittest
from unittest.mock import patch

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))

import ethernet_user as tool			# noqa: E402
from ethernet_user import ACK, FIN, PSH, RST, SYN, checksum	# noqa: E402

MAC = bytes.fromhex("02000000000a")
ROUTER, MACHINE = bytes((192, 168, 77, 1)), bytes((192, 168, 77, 2))
HOST = bytes((127, 0, 0, 1))			# only this test lets the machine reach it
TIMEOUT = 10


def free_port():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class Machine:
    """The end of the cable that is Athrill's, with just enough of a network stack"""

    def __init__(self, listener, address=MACHINE, mac=MAC):
        self.address, self.mac = address, mac
        self.cable = listener.accept()[0]
        self.cable.settimeout(TIMEOUT)

    def close(self):
        self.cable.close()

    def send(self, payload, kind=0x0800, mac=tool.ROUTER_MAC):
        frame = mac + self.mac + struct.pack(">H", kind) + payload
        self.cable.sendall(struct.pack(">I", len(frame)) + frame)
        return frame

    def exactly(self, size):
        data = b""
        while len(data) < size:
            more = self.cable.recv(size - len(data))
            if not more:
                raise ConnectionError
            data += more
        return data

    def receive_frame(self):
        return self.exactly(struct.unpack(">I", self.exactly(4))[0])

    def receive(self, kind=0x0800):
        """The payload of the next frame of this kind; its sizes and sums are checked."""
        while True:
            frame = self.receive_frame()
            assert 60 <= len(frame) <= 1514
            if frame[12:14] != struct.pack(">H", kind):
                continue
            if kind != 0x0800:
                return frame[14:]
            packet = frame[14:14 + struct.unpack(">H", frame[16:18])[0]]
            assert checksum(packet[:20]) == 0
            if packet[9] in (6, 17):
                assert checksum(packet[12:20] + struct.pack(">BBH", 0, packet[9], len(packet) - 20) + packet[20:]) == 0
            return packet

    def send_ip(self, target, protocol, payload, source=None, mac=tool.ROUTER_MAC):
        source = source or self.address
        head = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(payload), 0, 0, 64, protocol, 0, source, target)
        return self.send(head[:10] + struct.pack(">H", checksum(head)) + head[12:] + payload, mac=mac)

    def send_udp(self, target, port, data, source_port=5000, **others):
        return self.send_ip(target, 17, struct.pack(">HHHH", source_port, port, 8 + len(data), 0) + data, **others)

    def send_tcp(self, target, port, target_port, sequence, number, flags, data=b"", window=8000, options=b""):
        size = (20 + len(options)) << 2
        self.send_ip(target, 6, struct.pack(">HHIIBBHHH", port, target_port, sequence, number, size, flags, window, 0, 0)
                     + options + data)

    def receive_tcp(self):
        """(port, target port, sequence, number, flags, window, options, data)"""
        packet = self.receive()
        assert packet[9] == 6
        port, target_port, sequence, number, size, flags, window = struct.unpack(">HHIIBBH", packet[20:36])
        return port, target_port, sequence, number, flags, window, packet[40:20 + (size >> 2)], packet[20 + (size >> 2):]

    def say_hello(self, mac=tool.BROADCAST_MAC):
        """An ARP request, after which the router knows the machine"""
        self.send(b"\0\1\x08\0\6\4\0\1" + self.mac + self.address + b"\0" * 6 + ROUTER, 0x0806, mac)
        return self.receive(0x0806)[:28]


class NetworkTest(unittest.TestCase):
    closed = False

    def setUp(self):
        self.listener = socket.create_server(("127.0.0.1", 0))
        self.listener.settimeout(TIMEOUT)
        self.addCleanup(self.listener.close)
        self.forwarded = free_port()
        self.network = tool.Network(self.listener.getsockname(), [(self.forwarded, 22)],
                                    ipaddress.IPv4Network("192.168.77.0/24"), self.closed)
        outside = self.network.is_outside
        self.network.is_outside = lambda address: address == HOST or outside(address)
        threading.Thread(target=self.network.run, daemon=True).start()
        self.machine = Machine(self.listener)
        self.addCleanup(lambda: self.machine.close())

    def test_arp_and_ping(self):
        self.assertEqual(self.machine.say_hello(), b"\0\1\x08\0\6\4\0\2" + tool.ROUTER_MAC + ROUTER + MAC + MACHINE)
        request = b"\x08\0\0\0" + b"\0\1\0\2" + b"abc"
        self.machine.send_ip(ROUTER, 1, request[:2] + struct.pack(">H", checksum(request)) + request[4:])
        reply = self.machine.receive()
        self.assertEqual((reply[9], reply[12:20], reply[20], reply[24:]), (1, ROUTER + MACHINE, 0, b"\0\1\0\2abc"))
        self.assertEqual(checksum(reply[20:]), 0)

    def dhcp(self, options):
        message = b"\1\1\6\0" + b"abcd" + b"\0" * 20 + MAC + b"\0" * 202 + b"\x63\x82\x53\x63" + options + b"\xff"
        self.machine.send_udp(b"\xff" * 4, 67, message, 68, source=b"\0" * 4, mac=tool.BROADCAST_MAC)
        reply = self.machine.receive()
        self.assertEqual((reply[9], reply[12:24]), (17, ROUTER + b"\xff" * 4 + b"\0\x43\0\x44"))
        reply = reply[28:]
        self.assertEqual((reply[0], reply[4:8], reply[28:34], reply[236:240]), (2, b"abcd", MAC, b"\x63\x82\x53\x63"))
        found, at = {}, 240
        while reply[at] != 255:
            found[reply[at]] = reply[at + 2:at + 2 + reply[at + 1]]
            at += 2 + reply[at + 1]
        return reply[16:20], found

    def test_dhcp(self):
        address, options = self.dhcp(b"\x35\1\1")
        self.assertEqual((address, options[53]), (MACHINE, b"\2"))
        self.assertEqual((options[1], options[3], options[6], options[54]), (b"\xff\xff\xff\0", ROUTER, ROUTER, ROUTER))
        address, options = self.dhcp(b"\x35\1\3" + b"\x32\4" + MACHINE)
        self.assertEqual((address, options[53]), (MACHINE, b"\5"))
        address, options = self.dhcp(b"\x35\1\3" + b"\x32\4" + bytes((10, 0, 0, 9)))	# from another network
        self.assertEqual((address, options[53]), (b"\0" * 4, b"\6"))

    def test_names(self):
        def ask(name, kind):
            labels = b"".join(bytes((len(part),)) + part for part in name.split(b"."))
            question = labels + b"\0" + struct.pack(">HH", kind, 1)
            self.machine.send_udp(ROUTER, 53, b"\x12\x34\1\0\0\1\0\0\0\0\0\0" + question)
            reply = self.machine.receive()[28:]
            self.assertEqual((reply[:2], reply[12:12 + len(question)]), (b"\x12\x34", question))
            return struct.unpack(">HHH", reply[2:8]), reply[12 + len(question):]

        self.machine.say_hello()
        (flags, _, answers), records = ask(b"localhost", 1)
        self.assertEqual((flags, answers), (0x8180, len(records) // 16))
        self.assertEqual(records[:16], b"\xc0\x0c\0\1\0\1\0\0\0\x3c\0\4" + HOST)
        self.assertEqual(ask(b"localhost", 28), ((0x8180, 1, 0), b""))		# no IPv6
        self.machine.send_udp(ROUTER, 53, b"broken")				# is not answered
        self.assertEqual(ask(b"localhost", 28)[1], b"")

    def test_udp(self):
        self.machine.say_hello()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
            server.bind(("127.0.0.1", 0))
            server.settimeout(TIMEOUT)
            port = server.getsockname()[1]
            self.machine.send_udp(HOST, port, b"question")
            data, client = server.recvfrom(100)
            server.sendto(data + b" answered", client)
        reply = self.machine.receive()
        self.assertEqual(reply[12:24], HOST + MACHINE + struct.pack(">HH", port, 5000))
        self.assertEqual(reply[28:], b"question answered")

    def open_from_host(self, window=8000):
        client = socket.create_connection(("127.0.0.1", self.forwarded), TIMEOUT)
        self.addCleanup(client.close)
        port, target_port, first, _, flags, _, options, _ = self.machine.receive_tcp()
        self.assertEqual((target_port, flags, options), (22, SYN, b"\2\4" + struct.pack(">H", 1460)))
        self.machine.send_tcp(ROUTER, 22, port, 1000, first + 1, SYN | ACK, window=window, options=b"\2\4\5\xb4")
        _, _, sequence, number, flags, _, _, _ = self.machine.receive_tcp()
        self.assertEqual((sequence, number, flags), ((first + 1) & 0xFFFFFFFF, 1001, ACK))
        return client, port, sequence

    def test_forward(self):
        self.machine.say_hello()
        client, port, sequence = self.open_from_host()
        client.sendall(b"hello")
        got = self.machine.receive_tcp()
        self.assertEqual((got[2], got[4], got[7]), (sequence, ACK | PSH, b"hello"))
        self.machine.send_tcp(ROUTER, 22, port, 1001, sequence + 5, ACK | PSH, b"answer")
        self.assertEqual(client.recv(100), b"answer")
        self.assertEqual(self.machine.receive_tcp()[3], 1007)
        self.machine.send_tcp(ROUTER, 22, port, 1001, sequence + 5, ACK | PSH, b"answer!")	# again, and one byte more
        self.assertEqual(client.recv(100), b"!")
        self.assertEqual(self.machine.receive_tcp()[3], 1008)
        self.machine.send_tcp(ROUTER, 22, port, 2000, sequence + 5, ACK | PSH, b"too early")
        self.assertEqual(self.machine.receive_tcp()[3], 1008)
        client.shutdown(socket.SHUT_WR)
        self.assertEqual(self.machine.receive_tcp()[4], ACK | FIN)
        self.machine.send_tcp(ROUTER, 22, port, 1008, sequence + 6, ACK | FIN)
        self.assertEqual(self.machine.receive_tcp()[3], 1009)
        self.assertEqual(client.recv(100), b"")

    def test_window_and_resending(self):
        self.machine.say_hello()
        client, port, sequence = self.open_from_host(window=3)
        client.sendall(b"abcdef")
        self.assertEqual(self.machine.receive_tcp()[7], b"abc")
        self.assertEqual(self.machine.receive_tcp()[7], b"abc")		# nobody has acknowledged it
        self.machine.send_tcp(ROUTER, 22, port, 1001, sequence + 3, ACK, window=0)
        self.assertEqual(self.machine.receive_tcp()[7], b"d")			# asks for the window
        self.machine.send_tcp(ROUTER, 22, port, 1001, sequence + 4, ACK, window=100)
        self.assertEqual(self.machine.receive_tcp()[7], b"ef")
        self.machine.send_tcp(ROUTER, 22, port, 1001, sequence + 6, RST | ACK)
        self.assertEqual(client.recv(100), b"")

    def test_to_outside(self):
        self.machine.say_hello()
        content = bytes(range(256)) * 1000
        with socket.create_server(("127.0.0.1", 0)) as server:
            server.settimeout(TIMEOUT)
            port = server.getsockname()[1]
            self.machine.send_tcp(HOST, 7000, port, 99, 0, SYN, options=b"\2\4\2\0")		# 512 bytes a segment
            peer = server.accept()[0]
        self.addCleanup(peer.close)
        _, _, first, number, flags, _, _, _ = self.machine.receive_tcp()
        self.assertEqual((number, flags), (100, SYN | ACK))
        threading.Thread(target=lambda: (peer.sendall(content), peer.shutdown(socket.SHUT_WR)), daemon=True).start()
        expected, received, ended = (first + 1) & 0xFFFFFFFF, b"", False
        self.machine.send_tcp(HOST, 7000, port, 100, expected, ACK)
        while not ended:
            _, _, sequence, _, flags, _, _, data = self.machine.receive_tcp()
            self.assertLessEqual(len(data), 512)
            if sequence == expected:
                received += data
                ended = bool(flags & FIN)
                expected = (expected + len(data) + ended) & 0xFFFFFFFF
            self.machine.send_tcp(HOST, 7000, port, 100, expected, ACK)
        self.assertEqual(received, content)

    def test_nobody_there(self):
        self.machine.say_hello()
        self.machine.send_tcp(HOST, 7000, free_port(), 99, 0, SYN)
        _, _, _, number, flags, _, _, _ = self.machine.receive_tcp()
        self.assertEqual((number, flags), (100, RST | ACK))

    def test_athrill_again(self):
        self.machine.say_hello()
        client, _, _ = self.open_from_host()
        self.machine.close()
        self.assertEqual(client.recv(100), b"")
        self.machine = Machine(self.listener)
        self.machine.say_hello()
        self.open_from_host()


class TwoCablesTest(unittest.TestCase):
    def setUp(self):
        self.listeners = [socket.socket(), socket.socket()]
        for listener in self.listeners:
            self.addCleanup(listener.close)
            listener.bind(("127.0.0.1", 0))
            listener.settimeout(TIMEOUT)
        self.listeners[1].listen()
        subnet = ipaddress.IPv4Network("192.168.77.0/24")
        first = self.first = tool.Network(self.listeners[0].getsockname(), [], subnet, True)
        self.second = tool.Network(self.listeners[1].getsockname(), [], subnet, True, first)
        self.addCleanup(first.selector.close)
        for cable in first.cables:
            self.addCleanup(cable.waker.close)
            self.addCleanup(cable.woken.close)
            self.addCleanup(lambda c=cable: c.cable and c.disconnect_cable())
        first.selector.modify(first.woken, tool.selectors.EVENT_READ, lambda _: sys.exit())
        thread = threading.Thread(target=first.run, daemon=True)
        thread.start()
        self.addCleanup(thread.join, TIMEOUT)
        self.addCleanup(first.wake)
        self.b = Machine(self.listeners[1], bytes((192, 168, 77, 3)), bytes.fromhex("02000000000b"))
        self.addCleanup(self.b.close)

    def join(self):
        self.listeners[0].listen()
        self.a = Machine(self.listeners[0])
        self.addCleanup(self.a.close)

    def test_dhcp(self):
        def ask(machine, options):
            message = b"\1\1\6\0" + b"abcd" + b"\0" * 20 + machine.mac + b"\0" * 202 + b"\x63\x82\x53\x63"
            machine.send_udp(b"\xff" * 4, 67, message + options + b"\xff", 68, source=b"\0" * 4, mac=tool.BROADCAST_MAC)
            reply = machine.receive()[28:]
            return reply[16:20], reply[242]

        self.assertEqual(ask(self.b, b"\x35\1\1"), (self.b.address, 2))
        self.join()
        self.assertEqual(ask(self.a, b"\x35\1\1"), (MACHINE, 2))
        self.assertEqual(ask(self.a, b"\x35\1\3\x32\4" + self.b.address), (b"\0" * 4, 6))

    def test_arp(self):
        self.join()
        head = b"\0\1\x08\0\6\4"
        a, b = self.a.mac + self.a.address, self.b.mac + self.b.address
        question = self.a.send(head + b"\0\1" + a + b"\0" * 6 + self.b.address, 0x0806, tool.BROADCAST_MAC)
        self.assertEqual(self.b.receive_frame(), question)
        with patch.object(self.second, "arp") as router:
            answer = self.b.send(head + b"\0\2" + b + a, 0x0806, self.a.mac)
            self.assertEqual(self.a.receive_frame(), answer)
            router.assert_not_called()

    def test_udp(self):
        self.b.say_hello()
        self.join()
        frames = [self.a.send_udp(self.b.address, 7000, bytes([i]) * 18, mac=self.b.mac) for i in range(20)]
        self.assertEqual([self.b.receive_frame() for _ in frames], frames)
        answer = self.b.send_udp(self.a.address, 5000, b"answer", 7000, mac=self.a.mac)
        self.assertEqual(self.a.receive_frame(), answer)

    def test_again(self):
        self.b.say_hello()
        self.join()
        self.a.say_hello(tool.ROUTER_MAC)
        self.a.close()
        self.assertEqual(self.b.say_hello(tool.ROUTER_MAC)[8:18], tool.ROUTER_MAC + ROUTER)
        self.join()
        question = self.a.send_udp(self.b.address, 7000, b"again", mac=self.b.mac)
        self.assertEqual(self.b.receive_frame(), question)
        answer = self.b.send_udp(self.a.address, 5000, b"yes", mac=self.a.mac)
        self.assertEqual(self.a.receive_frame(), answer)

    def test_same_mac(self):
        self.b.say_hello()
        self.join()
        log = io.StringIO()
        with patch.object(sys, "stderr", log):
            self.a.mac = self.b.mac
            request = b"\0\1\x08\0\6\4\0\1" + self.a.mac + self.a.address + b"\0" * 6 + ROUTER
            for _ in range(2):
                self.a.send(request, 0x0806, tool.BROADCAST_MAC)
            self.a.mac = MAC
            self.assertEqual(self.a.say_hello()[18:24], MAC)
            self.assertEqual(self.b.receive_frame()[6:12], MAC)
        self.assertEqual(len(log.getvalue().splitlines()), 1)
        for listener in self.listeners:
            self.assertIn(":%d" % listener.getsockname()[1], log.getvalue())
        self.assertIn(self.b.mac.hex(":"), log.getvalue())
        self.assertIn("MAC address", log.getvalue())


class CommandTest(unittest.TestCase):
    def test_bad_cables(self):
        a, b = "127.0.0.1:7700", "127.0.0.1:7701"
        for args, message in (([a, a], "same cable"), ([a, b, "--subnet", "192.168.77.0/30"], "too small")):
            result = subprocess.run([sys.executable, tool.__file__] + args, capture_output=True, text=True, timeout=TIMEOUT)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(message, result.stderr)


class ClosedTest(unittest.TestCase):
    def test_addresses(self):
        for closed, address, allowed in ((False, "198.51.100.1", True), (True, "198.51.100.1", False),
                                         (False, "127.0.0.1", False), (False, "192.168.77.9", False),
                                         (False, "224.0.0.251", False), (False, "255.255.255.255", False)):
            network = tool.Network(("127.0.0.1", 1), [], ipaddress.IPv4Network("192.168.77.0/24"), closed)
            self.addCleanup(network.waker.close)
            self.addCleanup(network.woken.close)
            self.addCleanup(network.selector.close)
            self.assertEqual(network.is_outside(ipaddress.IPv4Address(address).packed), allowed, address)


if __name__ == "__main__":
    unittest.main()
