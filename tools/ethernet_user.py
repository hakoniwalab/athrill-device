#!/usr/bin/env python3
"""A small network for machines in Athrill, without rights or tools of the host:

    ethernet_user.py <host>:<port> ... [--forward <port>:<port of the first machine>] ...

Joins the cables of Athrill's network cards (DEVICE_CONFIG_ETHERNET_TCP_PORT,
DEVICE_CONFIG_W5500_TCP_PORT or DEVICE_CONFIG_WIFI_TCP_PORT) and is, for each machine, a router with DHCP and DNS.
Programs of the host reach the first machine by the forwarded ports of 127.0.0.1:

    ethernet_user.py 127.0.0.1:7700 --forward 2222:22
    ssh -p 2222 <user>@127.0.0.1

With two cables the machines also talk to each other directly. They get 192.168.77.2 and
192.168.77.3 in the order here. Give each its own MAC address:

    ethernet_user.py 127.0.0.1:7700 127.0.0.1:7701

The machine reaches with TCP and UDP what this program can reach by IPv4, but not the
host's own 127.0.0.1; --closed keeps it from everything outside. A router's address
answers ping; ping does not go further. For everything else an interface of the
host is needed: ethernet_tap.py.

It needs Python 3.8 and no other package, on Linux, macOS and Windows. It tries again
until Athrill is there, and when Athrill starts again.

From RFC 791, 768, 826, 1035, 2131, 5227 and 9293. The cable loses nothing and keeps the
order, so what comes in another order is only acknowledged and has to come again.

Copyright 2026 Hakoniwa Laboratory
SPDX-License-Identifier: MIT
"""
import argparse
import ipaddress
from itertools import islice
import queue
import selectors
import socket
import struct
import sys
import threading
import time

ROUTER_MAC = bytes.fromhex("020000000001")
BROADCAST_MAC = b"\xff" * 6
FRAME_MAX = 1518
SEGMENT = 1460			# bytes of TCP in a frame
WINDOW = 65535
BUFFER = 4 * WINDOW		# how much waits for the machine in a connection
RESEND = 1.0			# seconds; it doubles
RESEND_TIMES = 7
UDP_IDLE = 60.0
LEASE = 86400
FIN, SYN, RST, PSH, ACK = 1, 2, 4, 8, 16


def checksum(data):
    if len(data) % 2:
        data += b"\0"
    total = sum(struct.unpack(f">{len(data) // 2}H", data))
    while total > 0xFFFF:
        total = (total & 0xFFFF) + (total >> 16)
    return total ^ 0xFFFF


def after(a, b):
    """Sequence number a is after b."""
    return 0 < ((a - b) & 0xFFFFFFFF) < 0x80000000


def would_block(error):
    return isinstance(error, (BlockingIOError, InterruptedError))


class Connection:
    """One TCP connection: a socket of the host and its other end in the machine"""

    def __init__(self, network, key, sock, connected):
        self.network, self.key, self.sock = network, key, sock
        self.connected = connected		# the socket is
        self.established = False		# the machine's end is
        self.closed = False
        self.first = int.from_bytes(struct.pack(">d", time.monotonic())[4:], "big")
        self.acknowledged = self.next = self.first
        self.expected = 0			# the next byte from the machine
        self.window = 0				# the machine's
        self.segment = SEGMENT
        self.waiting = bytearray()		# for the machine, from `acknowledged` on
        self.received = bytearray()		# for the socket
        self.ended = False			# the socket gives no more
        self.fin_sent = False
        self.machine_ended = False
        self.resend_at = None
        self.resends = 0
        self.watched = 0

    # the machine's side

    def send(self, flags, sequence, data=b"", options=b""):
        self.network.send_tcp(self.key, sequence, self.expected, flags,
                              max(0, WINDOW - len(self.received)), data, options)

    def open(self):
        """The first segment to the machine: SYN, and ACK if it was the machine that began"""
        options = struct.pack(">BBH", 2, 4, SEGMENT)
        self.send(SYN | (ACK if self.expected else 0), self.first, options=options)
        self.next = (self.first + 1) & 0xFFFFFFFF
        self.resend_later()

    def resend_later(self):
        self.resend_at = time.monotonic() + RESEND * (1 << self.resends)

    def push(self):
        """Sends what the machine has room for."""
        if not self.established:
            return
        while not self.fin_sent:
            sent = (self.next - self.acknowledged) & 0xFFFFFFFF
            data = bytes(self.waiting[sent:sent + min(self.segment, max(0, self.window - sent))])
            last = self.ended and sent + len(data) == len(self.waiting)
            if not data and not last:
                break
            self.send(ACK | (PSH if data else 0) | (FIN if last else 0), self.next, data)
            self.next = (self.next + len(data) + last) & 0xFFFFFFFF
            self.fin_sent = last
            if self.resend_at is None:
                self.resend_later()
        if self.resend_at is None and self.waiting:		# the window is closed: asks again
            self.resend_later()

    def resend(self):
        self.resends += 1
        if self.resends > RESEND_TIMES:
            self.abort()
            return
        if not self.established:
            self.open()
            return
        self.next = self.acknowledged
        self.fin_sent = False
        if self.window == 0 and self.waiting:			# one byte, which tells the window
            self.send(ACK | PSH, self.next, bytes(self.waiting[:1]))
        else:
            self.push()
        self.resend_later()

    def take_acknowledgement(self, number, window):
        self.window = window
        if window == 0:					# it is there and has no room yet
            self.resends = 0
        if not after(number, self.acknowledged):
            return
        count = (number - self.acknowledged) & 0xFFFFFFFF
        if not self.established:
            if number != (self.first + 1) & 0xFFFFFFFF:
                return
            self.established = True
            count = 0
        del self.waiting[:count]				# the FIN has no byte there
        self.acknowledged = number
        if after(number, self.next):				# of the byte that asked for the window
            self.next = number
        self.resends = 0
        self.resend_at = None
        if self.next != number:
            self.resend_later()
        if self.fin_sent and self.next == number and self.machine_ended:
            self.close()

    def from_machine(self, sequence, number, flags, window, options, data):
        if flags & RST:
            self.close()
            return
        if flags & SYN:
            if self.established or (self.expected and self.expected != (sequence + 1) & 0xFFFFFFFF):
                return
            self.segment = min(SEGMENT, options or 536)
            self.expected = (sequence + 1) & 0xFFFFFFFF
            if not flags & ACK:					# the machine begins: `open` answers
                return
        if flags & ACK:
            self.take_acknowledgement(number, window)
        if self.closed or not self.established:
            return
        news = bool(data or flags & (FIN | SYN))
        end = (sequence + len(data)) & 0xFFFFFFFF
        begun = (self.expected - sequence) & 0xFFFFFFFF		# a part that came before
        if data and begun <= len(data) and not flags & SYN:
            data = data[begun:][:WINDOW - len(self.received)]
            self.received += data
            self.expected = (self.expected + len(data)) & 0xFFFFFFFF
            self.to_socket()
        if flags & FIN and not self.machine_ended and not self.closed and self.expected == end:
            self.expected = (self.expected + 1) & 0xFFFFFFFF
            self.machine_ended = True
            self.to_socket()
        if news and not self.closed:
            self.send(ACK, self.next)
        if self.fin_sent and self.next == self.acknowledged and self.machine_ended:
            self.close()
            return
        self.push()
        self.watch()

    # the socket's side

    def to_socket(self):
        if not self.connected:
            return
        full = len(self.received) > WINDOW // 2
        try:
            while self.received:
                del self.received[:self.sock.send(self.received)]
            if self.machine_ended:
                self.sock.shutdown(socket.SHUT_WR)
        except OSError as error:
            if not would_block(error):
                self.abort()
                return
        if full and len(self.received) <= WINDOW // 2:		# there is room again
            self.send(ACK, self.next)

    def watch(self):
        if self.closed:
            return
        events = 0
        if not self.connected or self.received:
            events |= selectors.EVENT_WRITE
        if self.connected and self.established and not self.ended and len(self.waiting) < BUFFER:
            events |= selectors.EVENT_READ
        if events != self.watched:
            self.network.watch(self.sock, events, self.watched, self)
            self.watched = events

    def ready(self, events):
        if events & selectors.EVENT_WRITE and not self.connected:
            if self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR) != 0:
                self.abort()
                return
            self.connected = True
            self.open()
        elif events & selectors.EVENT_WRITE:
            self.to_socket()
        if events & selectors.EVENT_READ and not self.closed:
            try:
                data = self.sock.recv(BUFFER)
            except OSError as error:
                if not would_block(error):
                    self.abort()
                return
            self.ended = not data
            self.waiting += data
            self.push()
        self.watch()

    def abort(self):
        if not self.closed:
            self.send(RST | ACK, self.next)
            self.close()

    def close(self):
        self.closed = True
        if self.watched:
            self.network.watch(self.sock, 0, self.watched, self)
            self.watched = 0
        self.sock.close()
        self.network.connections.pop(self.key, None)


class Names:
    """DNS: the host looks the names up, each in a thread, as that may take long."""

    def __init__(self, network):
        self.network = network
        self.answers = queue.Queue()

    @staticmethod
    def question(message):
        """The name, type and the end of the only question"""
        labels, at = [], 12
        while message[at]:
            size = message[at]
            if size > 63 or at + 1 + size >= len(message):
                raise ValueError
            labels.append(message[at + 1:at + 1 + size].decode("ascii"))
            at += 1 + size
        return ".".join(labels), struct.unpack(">HH", message[at + 1:at + 5]), at + 5

    def ask(self, message, reply_to):
        try:
            flags, questions = struct.unpack(">HH", message[2:6])
            name, kind, end = self.question(message)
            if flags & 0xF800 or questions != 1:
                raise ValueError
        except (ValueError, IndexError, struct.error):
            return
        threading.Thread(target=self.look_up, args=(message, name, kind, end, reply_to), daemon=True).start()

    def look_up(self, message, name, kind, end, reply_to):
        addresses, code = [], 0
        if kind == (1, 1):				# an IPv4 address; there is nothing else here
            try:
                found = socket.getaddrinfo(name, None, socket.AF_INET, socket.SOCK_STREAM)
                addresses = [item[4][0] for item in found][:8]
            except OSError as error:
                code = 3 if getattr(error, "errno", 0) == socket.EAI_NONAME else 2
        head = message[:2] + struct.pack(">HHHHH", 0x8180 | code, 1, len(addresses), 0, 0)
        records = b"".join(struct.pack(">HHHIH", 0xC00C, 1, 1, 60, 4) + socket.inet_aton(a) for a in addresses)
        self.answers.put((reply_to, head + message[12:end] + records))
        self.network.wake()


class Network:
    def __init__(self, cable, forwards, subnet, closed, first=None):
        self.cable_address, self.closed = cable, closed
        self.selector = first.selector if first else selectors.DefaultSelector()
        self.cables = first.cables if first else []
        hosts = subnet.hosts()
        self.subnet, self.router = subnet, next(hosts).packed
        self.machine = next(islice(hosts, len(self.cables), None)).packed
        self.cables.append(self)
        self.station = None			# the address of its machine, by its last frame
        self.warned = False
        self.retry_at = 0.0
        self.machine_mac = None
        self.cable = None
        self.incoming, self.outgoing = bytearray(), bytearray()
        self.connections, self.flows = {}, {}
        self.next_port = 49152
        self.identification = 0
        self.names = Names(self)
        self.waker, self.woken = socket.socketpair()
        self.woken.setblocking(False)
        self.selector.register(self.woken, selectors.EVENT_READ, self.take_answers)
        for port, machine_port in forwards:
            listener = socket.socket()
            if sys.platform != "win32":
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("127.0.0.1", port))
            listener.listen()
            listener.setblocking(False)
            self.selector.register(listener, selectors.EVENT_READ,
                                   lambda _, s=listener, p=machine_port: self.accept(s, p))

    # what Connection uses

    def watch(self, sock, events, before, connection):
        if not events:
            self.selector.unregister(sock)
        elif before:
            self.selector.modify(sock, events, connection.ready)
        else:
            self.selector.register(sock, events, connection.ready)

    def wake(self):
        self.waker.send(b"\0")

    # the cable

    def connect_cable(self):
        try:
            self.cable = socket.create_connection(self.cable_address, 1 if len(self.cables) == 1 else 0.2)
        except OSError:
            self.retry_at = time.monotonic() + (0 if len(self.cables) == 1 else 1)	# the others go on
            return
        self.cable.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.cable.setblocking(False)
        self.warned = False
        self.incoming, self.outgoing = bytearray(), bytearray()
        self.selector.register(self.cable, selectors.EVENT_READ, self.cable_ready)

    def disconnect_cable(self):
        self.selector.unregister(self.cable)
        self.cable.close()
        self.cable = None
        self.station = None
        self.machine_mac = None
        for connection in list(self.connections.values()):
            connection.close()
        for key in list(self.flows):
            self.close_flow(key)

    def cable_ready(self, events):
        try:
            if events & selectors.EVENT_READ:
                data = self.cable.recv(1 << 18)
                if not data:
                    raise ConnectionResetError
                self.incoming += data
            self.flush()
        except OSError as error:
            if not would_block(error):
                self.disconnect_cable()
                return
        at = 0
        while len(self.incoming) - at >= 4:
            size = struct.unpack_from(">I", self.incoming, at)[0]
            if size > FRAME_MAX:
                sys.exit(f"ethernet_user: a frame of {size} bytes: this is not the cable of an Athrill")
            if len(self.incoming) - at < 4 + size:
                break
            self.from_machine(bytes(self.incoming[at + 4:at + 4 + size]))
            at += 4 + size
        del self.incoming[:at]

    def flush(self):
        try:
            while self.outgoing:
                del self.outgoing[:self.cable.send(self.outgoing)]
        finally:
            events = selectors.EVENT_READ | (selectors.EVENT_WRITE if self.outgoing else 0)
            self.selector.modify(self.cable, events, self.cable_ready)

    def send_frame(self, mac, kind, payload):
        if self.cable is None:
            return
        frame = (mac + ROUTER_MAC + struct.pack(">H", kind) + payload).ljust(60, b"\0")
        self.queue_frame(frame)

    def queue_frame(self, frame):
        self.outgoing += struct.pack(">I", len(frame)) + frame
        # the loop sends it
        self.selector.modify(self.cable, selectors.EVENT_READ | selectors.EVENT_WRITE, self.cable_ready)

    def send_ip(self, source, target, protocol, payload, mac=None):
        mac = mac or self.machine_mac
        if mac is None:
            return
        self.identification = (self.identification + 1) & 0xFFFF
        head = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(payload), self.identification, 0x4000, 64, protocol, 0,
                           source, target)
        self.send_frame(mac, 0x0800, head[:10] + struct.pack(">H", checksum(head)) + head[12:] + payload)

    def send_udp(self, source, source_port, target, port, data, mac=None):
        size = 8 + len(data)
        if 20 + size > 1500:
            return						# in pieces: not here
        head = struct.pack(">HHHH", source_port, port, size, 0)
        total = checksum(source + target + struct.pack(">BBH", 0, 17, size) + head + data) or 0xFFFF
        self.send_ip(source, target, 17, head[:6] + struct.pack(">H", total) + data, mac)

    def send_tcp(self, key, sequence, number, flags, window, data=b"", options=b""):
        address, port, machine_port = key
        head = struct.pack(">HHIIBBHHH", port, machine_port, sequence, number, (20 + len(options)) << 2, flags, window, 0, 0)
        segment = head + options + data
        total = checksum(address + self.machine + struct.pack(">BBH", 0, 6, len(segment)) + segment)
        self.send_ip(address, self.machine, 6, segment[:16] + struct.pack(">H", total) + segment[18:])

    # what comes from the machine

    def from_machine(self, frame):
        if len(frame) >= 12:
            target, source = frame[:6], frame[6:12]
            others = [c for c in self.cables if c is not self and c.cable is not None]
            for other in others:
                if source == other.station:
                    if not self.warned:
                        here, there = (f"{h}:{p}" for h, p in (self.cable_address, other.cable_address))
                        print(f"ethernet_user: {here} and {there} use {source.hex(':')}. "
                              "Give each machine its own MAC address.", file=sys.stderr)
                        self.warned = True
                    return
            self.station = source
            group = target[0] & 1
            for other in others:
                if group or target == other.station:
                    if len(other.outgoing) <= BUFFER:
                        other.queue_frame(frame)
                    if not group:
                        return
        if len(frame) < 34 or frame[:6] not in (ROUTER_MAC, BROADCAST_MAC):
            return
        kind = struct.unpack(">H", frame[12:14])[0]
        try:
            if kind == 0x0806:
                self.arp(frame[14:42])
            elif kind == 0x0800:
                self.ip(frame[6:12], frame[14:])
        except (struct.error, IndexError):
            pass						# too short

    def arp(self, packet):
        head, operation = packet[:6], struct.unpack(">H", packet[6:8])[0]
        mac, address, target = packet[8:14], packet[14:18], packet[24:28]
        if head != b"\0\1\x08\0\6\4" or operation != 1 or target != self.router:
            return
        if address == self.machine:
            self.machine_mac = mac
        self.send_frame(mac, 0x0806, head + b"\0\2" + ROUTER_MAC + self.router + mac + address)

    def ip(self, mac, packet):
        head = (packet[0] & 15) * 4
        size, _, fragment = struct.unpack(">HHH", packet[2:8])
        if packet[0] >> 4 != 4 or fragment & 0x3FFF or not 20 <= head <= size <= len(packet):
            return
        source, target, payload = packet[12:16], packet[16:20], packet[head:size]
        if packet[9] == 17 and payload[2:4] == b"\0\x43":
            self.dhcp(mac, payload[8:])
            return
        if source != self.machine:
            return
        self.machine_mac = mac
        if packet[9] == 1 and target == self.router and payload[0] == 8:
            reply = b"\0\0\0\0" + payload[4:]
            self.send_ip(self.router, source, 1, b"\0\0" + struct.pack(">H", checksum(reply)) + payload[4:])
        elif packet[9] == 17:
            self.udp(target, payload)
        elif packet[9] == 6:
            self.tcp(target, payload)

    def dhcp(self, mac, message):
        if message[0] != 1 or message[236:240] != b"\x63\x82\x53\x63":
            return
        options, at = {}, 240
        while at < len(message) and message[at] != 255:
            if message[at] == 0:
                at += 1
                continue
            options[message[at]] = message[at + 2:at + 2 + message[at + 1]]
            at += 2 + message[at + 1]
        kind = options.get(53, b"\0")[0]
        if kind not in (1, 3) or options.get(54, self.router) != self.router:
            return
        wanted = options.get(50) or message[12:16]
        if kind == 1:
            answer = 2					# offer
        else:
            answer = 5 if wanted == self.machine else 6		# yes or no
        reply = b"\2" + message[1:3] + b"\0" + message[4:8] + b"\0\0" + message[10:12] + b"\0" * 4
        reply += (self.machine if answer != 6 else b"\0" * 4) + self.router + b"\0" * 4 + message[28:44] + b"\0" * 192
        reply += message[236:240] + bytes((53, 1, answer, 54, 4)) + self.router
        if answer != 6:
            reply += b"\x33\4" + struct.pack(">I", LEASE) + b"\1\4" + self.subnet.netmask.packed
            reply += b"\3\4" + self.router + b"\6\4" + self.router
        self.send_udp(self.router, 67, b"\xff" * 4, 68, (reply + b"\xff").ljust(300, b"\0"), BROADCAST_MAC)

    def is_outside(self, address):
        """The machine may reach it: not the host itself, nor a group."""
        ip = ipaddress.IPv4Address(address)
        return not (self.closed or ip in self.subnet or ip.is_loopback or ip.is_multicast or ip.is_unspecified
                    or ip.is_reserved)

    def udp(self, target, datagram):
        port, target_port = struct.unpack(">HH", datagram[:4])
        data = datagram[8:]
        if target == self.router:
            if target_port == 53:
                self.names.ask(data, port)
            return
        if not self.is_outside(target):
            return
        key = (target, target_port, port)
        flow = self.flows.get(key)
        if flow is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            flow = self.flows[key] = [sock, 0.0]
            self.selector.register(sock, selectors.EVENT_READ, lambda _, k=key: self.from_flow(k))
        flow[1] = time.monotonic()
        try:
            flow[0].sendto(data, (socket.inet_ntoa(target), target_port))
        except OSError:
            pass

    def from_flow(self, key):
        try:
            data, sender = self.flows[key][0].recvfrom(65535)
        except OSError:
            return
        if sender == (socket.inet_ntoa(key[0]), key[1]):
            self.flows[key][1] = time.monotonic()
            self.send_udp(key[0], key[1], self.machine, key[2], data)

    def close_flow(self, key):
        sock = self.flows.pop(key)[0]
        self.selector.unregister(sock)
        sock.close()

    def tcp(self, target, segment):
        port, target_port, sequence, number, size, flags, window = struct.unpack(">HHIIBBH", segment[:16])
        key = (target, target_port, port)
        options, data = segment[20:(size >> 4) * 4], segment[(size >> 4) * 4:]
        connection = self.connections.get(key)
        if connection is None and flags & (SYN | ACK | RST) == SYN and self.is_outside(target):
            sock = socket.socket()
            sock.setblocking(False)
            try:
                sock.connect((socket.inet_ntoa(target), target_port))
            except OSError as error:
                if not would_block(error) and getattr(error, "errno", 0) not in (36, 115, 10035):	# in progress
                    sock.close()
                    sock = None
            if sock is not None:
                connection = self.connections[key] = Connection(self, key, sock, False)
        if connection is None:
            if not flags & RST:
                end = (sequence + len(data) + bool(flags & SYN) + bool(flags & FIN)) & 0xFFFFFFFF
                self.send_tcp(key, number if flags & ACK else 0, end, RST | ACK, 0)
            return
        connection.from_machine(sequence, number, flags, window, self.segment_size(options), data)
        connection.watch()

    @staticmethod
    def segment_size(options):
        at = 0
        while at + 1 < len(options) and options[at]:
            if options[at] == 2 and at + 4 <= len(options):
                return struct.unpack(">H", options[at + 2:at + 4])[0]
            at += 1 if options[at] == 1 else max(2, options[at + 1])
        return 0

    # what comes from the host

    def accept(self, listener, machine_port):
        try:
            sock = listener.accept()[0]
        except OSError:
            return
        if self.machine_mac is None:			# it has no address yet
            sock.close()
            return
        sock.setblocking(False)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        while (self.router, self.next_port, machine_port) in self.connections:
            self.next_port = 49152 + (self.next_port + 1 - 49152) % 16384
        key = (self.router, self.next_port, machine_port)
        self.next_port = 49152 + (self.next_port + 1 - 49152) % 16384
        connection = self.connections[key] = Connection(self, key, sock, True)
        connection.open()

    def take_answers(self, _):
        self.woken.recv(4096)
        while not self.names.answers.empty():
            port, message = self.names.answers.get()
            self.send_udp(self.router, 53, self.machine, port, message)

    def run(self):
        while True:
            for cable in self.cables:
                if cable.cable is None and cable.retry_at <= time.monotonic():
                    cable.connect_cable()
            timeouts = [c.resend_at for cable in self.cables for c in cable.connections.values()
                        if c.resend_at is not None]
            limit = 0.2 if any(c.cable is None for c in self.cables) else 1.0
            wait = min([limit] + [max(0.0, at - time.monotonic()) for at in timeouts])
            for key, events in self.selector.select(wait):
                if key.fileobj.fileno() >= 0:		# not closed by one before it
                    key.data(events)
            now = time.monotonic()
            for cable in self.cables:
                for connection in list(cable.connections.values()):
                    if connection.resend_at is not None and connection.resend_at <= now:
                        connection.resend()
                for key in [k for k, flow in cable.flows.items() if now - flow[1] > UDP_IDLE]:
                    cable.close_flow(key)


def forward(text):
    port, machine_port = (int(part) for part in text.split(":"))
    if not (0 < port < 65536 and 0 < machine_port < 65536):
        raise ValueError
    return port, machine_port


def main():
    parser = argparse.ArgumentParser(description="A small network for machines in Athrill: a router with DHCP and DNS.",
                                     epilog="For example, 127.0.0.1:7700 127.0.0.1:7701 gives the machines "
                                     "192.168.77.2 and 192.168.77.3. Give each its own MAC address. "
                                     "The network runs in the time of the host.")
    parser.add_argument("cable", nargs="+", help="<host>:<port> of each of Athrill's network cards")
    parser.add_argument("--forward", type=forward, action="append", default=[], metavar="PORT:PORT",
                        help="a port of 127.0.0.1 and the first machine's port that it leads to")
    parser.add_argument("--subnet", type=ipaddress.IPv4Network, default="192.168.77.0/24",
                        help="the first host is the router, then the machines in order (%(default)s)")
    parser.add_argument("--closed", action="store_true", help="the machine reaches nothing outside")
    options = parser.parse_args()
    cables = [(host, int(port)) for host, port in (c.rsplit(":", 1) for c in options.cable)]
    if len(set(cables)) != len(cables):
        sys.exit("ethernet_user: the same cable twice")
    if next(islice(options.subnet.hosts(), len(cables), None), None) is None:
        sys.exit("ethernet_user: the subnet is too small for the router and the machines")
    try:
        network = Network(cables[0], options.forward, options.subnet, options.closed)
        for cable in cables[1:]:
            Network(cable, [], options.subnet, options.closed, network)
    except OSError as error:
        sys.exit(f"ethernet_user: a port of --forward cannot be used: {error}")
    try:
        network.run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
