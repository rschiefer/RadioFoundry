#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The RadioFoundry Authors
"""The host bridge for USRP on the serial port (CONFIG_USRP_SERIAL, docs/spec/usb-audio.md 9.3): turns the radio's
cable into the UDP endpoint a radio has on the network (9.1), so tools/usrp_client.py, DVSwitch Analog_Bridge or an
AllStarLink node use a radio on a plain serial cable as one on PPP. Nothing to set up on the radio: it tells the
SLIP-framed datagrams from KISS by their content.

  usrp_serial_bridge.py                          the one radio found; UDP 34001 in on 127.0.0.1, out to 32001
  usrp_serial_bridge.py --port /dev/ttyUSB0 --bind 0.0.0.0 --peer 192.168.1.20
  usrp_serial_bridge.py --self-test

Datagrams pass through unchanged but for the client's sequence numbers: the radio has one sequence per host, so the
bridge numbers what it writes (the client's datagrams and its own PINGs) in one series. The radio sends ADPCM frames
(type 5, docs/spec/usrp-adpcm.md) and takes ADPCM or PING. A 16-bit PCM frame from a client is more than the line carries; the radio drops it (usrp.serial_bad), and
so does the bridge, with a count. The bridge sends PING while the client is silent, so the radio keeps serving it
(until 2 s after the last datagram); Ctrl-C sends a keyup 0 frame, which unkeys the radio, and stops.
"""
import argparse
import os
import select
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rfoundry_debug as dl  # noqa: E402

RADIO_PORT, PEER_PORT = 34001, 32001    # what a client sends to, and listens on (usb-audio.md 9.1)
HEADER = struct.Struct(">4sIIIIIII")
TYPE_PING, TYPE_ADPCM = 3, 5
MAX_DATAGRAM = 116                      # the ADPCM frame: the largest the radio takes on the serial port
PING_S = 0.5                            # a PING this often while the client sends nothing

END, ESC, ESC_END, ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD


def slip_encode(d):
    """RFC 1055, every frame opening with its own END, as the radio expects"""
    out = bytearray([END])
    for b in d:
        if b == END:
            out += bytes([ESC, ESC_END])
        elif b == ESC:
            out += bytes([ESC, ESC_ESC])
        else:
            out.append(b)
    out.append(END)
    return bytes(out)


class SlipDecoder:
    """Bytes in, whole datagrams out. Bytes outside a frame (the debug link's replies) are left out of them"""

    def __init__(self):
        self.buf = None                 # None: outside a frame
        self.esc = False
        self.bad = 0

    def feed(self, data):
        out = []
        for b in data:
            if b == END:
                if self.buf:            # a closing END
                    if self.esc:
                        self.bad += 1
                    else:
                        out.append(bytes(self.buf))
                    self.buf = None
                else:                   # an opening END, or END END
                    self.buf = bytearray()
                self.esc = False
            elif self.buf is None:
                continue
            elif self.esc:
                self.esc = False
                if b in (ESC_END, ESC_ESC):
                    self.buf.append(END if b == ESC_END else ESC)
                else:
                    self.bad += 1
                    self.buf = None
            elif b == ESC:
                self.esc = True
            else:
                self.buf.append(b)
        return out


def ping(seq):
    return HEADER.pack(b"USRP", seq, 0, 0, 0, TYPE_PING, 0, 0)


def unkey(seq):
    """An ADPCM frame of silence with keyup 0: the radio stops transmitting for this host"""
    return HEADER.pack(b"USRP", seq, 0, 0, 0, TYPE_ADPCM, 0, 0) + bytes(MAX_DATAGRAM - HEADER.size)


class Bridge:
    def __init__(self, port, sock, peer):
        """port: an open serial-like object (read, write, in_waiting); sock: a bound UDP socket; peer: (host, port)
        to send the radio's datagrams to until a client has sent one (then: that client)"""
        self.s, self.sock, self.peer = port, sock, peer
        self.dec = SlipDecoder()
        self.to_udp = self.to_radio = self.dropped = 0
        # the next sequence number to the radio: ahead of an earlier run's, which the radio would take as out of order
        self.seq = int(time.time() * 50) & 0xFFFFFFFF
        self.last_out = 0.0

    def write(self, d):
        """A datagram to the radio, numbered in the bridge's series"""
        d = bytearray(d)
        struct.pack_into(">I", d, 4, self.seq)
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.s.write(slip_encode(bytes(d)))

    def pump(self, now, wait=0.01):
        """One pass: the radio's datagrams to UDP, the client's to the radio, a PING when due"""
        n = self.s.in_waiting
        data = self.s.read(n) if n else b""
        for d in self.dec.feed(data):
            if d[:4] == b"USRP":
                self.sock.sendto(d, self.peer)
                self.to_udp += 1
        r, _, _ = select.select([self.sock], [], [], wait)
        if r:
            d, addr = self.sock.recvfrom(2048)
            if d[:4] != b"USRP" or not HEADER.size <= len(d) <= MAX_DATAGRAM:
                self.dropped += 1       # not a datagram (or shorter than its header), or PCM: too much for the line
            else:
                self.peer = (addr[0], PEER_PORT)
                self.write(d)
                self.to_radio += 1
                self.last_out = now
        if now - self.last_out >= PING_S:
            self.write(ping(0))
            self.last_out = now


def run(a):
    link = dl.DebugLink(a.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((a.bind, RADIO_PORT))
    b = Bridge(link.s, sock, (a.peer, PEER_PORT))
    print(f"usrp_serial_bridge: {link.port} <-> udp {a.bind}:{RADIO_PORT}, radio's audio to {a.peer}:{PEER_PORT}; "
          "Ctrl-C ends", flush=True)
    last_report = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            b.pump(now)
            if a.verbose and now - last_report >= 5:
                last_report = now
                print(f"to client {b.to_udp}, to radio {b.to_radio}, dropped {b.dropped}, bad SLIP {b.dec.bad}",
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        # unkeys (the radio's watchdogs would within a second anyway). The END first closes any frame cut short above,
        # so the unkey frame opens cleanly
        b.s.write(bytes([END]))
        b.write(unkey(0))
        time.sleep(0.1)
        link.close()
        sock.close()


class FakePort:
    def __init__(self):
        self.rx = bytearray()           # bytes the radio sends
        self.tx = bytearray()           # bytes written to the radio

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        d = bytes(self.rx[:n])
        del self.rx[:n]
        return d

    def write(self, d):
        self.tx += d
        return len(d)


def self_test():
    # SLIP: escapes, and a round trip of every byte value with debug link bytes between frames
    assert slip_encode(bytes([1, END, 2, ESC, 3])) == bytes([END, 1, ESC, ESC_END, 2, ESC, ESC_ESC, 3, END])
    d = bytes(range(256))
    dec = SlipDecoder()
    assert dec.feed(b"\xa5\x5a\x01" + slip_encode(d) + b"\xa5\x5a" + slip_encode(b"x")) == [d, b"x"]
    assert dec.feed(bytes([END, 0x41, ESC, 0x01, END])) == [] and dec.bad == 1
    # The unkey frame: an ADPCM datagram of the radio's size with keyup 0
    u = unkey(9)
    assert len(u) == MAX_DATAGRAM and u[:4] == b"USRP" and HEADER.unpack(u[:32])[3] == 0 and HEADER.unpack(u[:32])[5] == 5
    # The relay, over loopback UDP
    radio_side = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    radio_side.bind(("127.0.0.1", 0))
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.bind(("127.0.0.1", 0))
    port = FakePort()
    b = Bridge(port, radio_side, client.getsockname())
    b.seq = 0
    frame = HEADER.pack(b"USRP", 1, 0, 1, 0, 5, 0, 0) + bytes(84)
    port.rx += slip_encode(frame)
    b.pump(0.0, wait=0)
    assert client.recvfrom(2048)[0] == frame and b.to_udp == 1
    client.sendto(frame, radio_side.getsockname())
    b.pump(0.1, wait=0.5)
    assert SlipDecoder().feed(bytes(port.tx)) == [frame[:4] + struct.pack(">I", 0) + frame[8:]] and b.to_radio == 1
    client.sendto(HEADER.pack(b"USRP", 2, 0, 1, 0, 0, 0, 0) + bytes(320), radio_side.getsockname())
    b.pump(0.2, wait=0.5)
    assert b.dropped == 1 and b.to_radio == 1  # PCM: dropped
    client.sendto(b"USRP\x00\x01", radio_side.getsockname())
    b.pump(0.2, wait=0.5)
    assert b.dropped == 2 and b.to_radio == 1  # shorter than a header: dropped, not a crash
    port.tx.clear()
    b.pump(0.1 + PING_S, wait=0)
    got = SlipDecoder().feed(bytes(port.tx))
    assert len(got) == 1 and HEADER.unpack(got[0][:32])[5] == TYPE_PING
    # One sequence to the radio: a client starting again at 0 after the PINGs is numbered after them
    ping_seq = HEADER.unpack(got[0][:32])[1]
    port.tx.clear()
    client.sendto(HEADER.pack(b"USRP", 0, 0, 1, 0, 5, 0, 0) + bytes(84), radio_side.getsockname())
    b.pump(0.2 + PING_S, wait=0.5)
    got = SlipDecoder().feed(bytes(port.tx))
    assert len(got) == 1 and HEADER.unpack(got[0][:32])[1] == ping_seq + 1 and HEADER.unpack(got[0][:32])[3] == 1
    radio_side.close()
    client.close()
    print("usrp_serial_bridge self-test: ok")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", help="the radio's serial port (default: $RFOUNDRY_PORT or the one radio found)")
    p.add_argument("--bind", default="127.0.0.1", help="address to take the client's datagrams on (port 34001)")
    p.add_argument("--peer", default="127.0.0.1", help="where the radio's audio goes until a client sends (port 32001)")
    p.add_argument("-v", "--verbose", action="store_true", help="counters every 5 s")
    p.add_argument("--self-test", action="store_true")
    a = p.parse_args()
    if a.self_test:
        self_test()
        return 0
    try:
        run(a)
    except dl.DebugLinkError as e:
        print(f"usrp_serial_bridge: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
