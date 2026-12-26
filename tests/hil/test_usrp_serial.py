# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The RadioFoundry Authors
"""USRP on the serial port in SLIP frames (firmware with CONFIG_USRP_SERIAL, docs/spec/usb-audio.md 9.3). The tests
talk to the radio over its own debug link cable: the datagrams go out on the same port as SLIP frames between the
debug link's requests, with no setup step (tools/usrp_serial_bridge.py does the same for a client). The radio tells
them from KISS frames by content.

  test_usrp_serial_auto      nothing on air: a KISS frame isn't taken as USRP; ADPCM frames with keyup 0 are taken
                             as voice from the first one and key nothing, a 16-bit PCM frame (too long for the line)
                             and a bad escape are dropped and counted, and the radio stops serving the host on its
                             own 2 s after the last datagram
  test_usrp_serial_dmr_tx    radio_tx: a 1 kHz tone from the host as ADPCM keys a DMR call on the --dmr-freq channel,
                             lowest power; the bench modem hears one call from the radio's ID, ended by a terminator,
                             with voice in it; the radio unkeys on keyup 0"""
import os
import sys
import time

import pytest

from rfoundry_hil import skip
from hil_config import rig

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tools"))
import usrp_client  # noqa: E402
import usrp_serial_bridge as bridge  # noqa: E402



def need_serial(radio):
    if "USRP_SERIAL" not in radio.features():
        skip("not_built", "built without CONFIG_USRP_SERIAL")


def send(link, datagram):
    link.s.write(bridge.slip_encode(datagram))


@pytest.fixture
def link(radio):
    """The debug link, with the harness's hold (LINK_HOLD) let go for the test and taken back after it. A held port
    stays idle (debuglink.md 3.31), and this test's frames share the debug link's port, as a host's would without a
    debug link client. The hold is taken back once the radio has stopped serving the test as a host (2 s after its
    last datagram): until then the port's bytes are the host's, a hold request's too"""
    lk = radio.link
    held = lk._held
    lk.hold(False)
    yield lk
    if held:
        time.sleep(2.5)
        lk.hold(True)


def counters(link):
    v = link.view(["usrp"])
    return {k: int(v[k]) for k in v if k.startswith(("usrp.", "mux.")) and str(v[k]).isdigit()}


def delta(before, after, *keys):
    return {k: after[k] - before[k] for k in keys}


sent_seq = [0]                                  # the next sequence number, also when stream() is cut short


def first_seq():
    """A sequence number ahead of any earlier run's: the radio keeps one sequence per host and drops a frame up to 31
    behind it as out of order, so a rerun starting at a fixed number would lose its first frames"""
    return int(time.time() * 50) & 0xFFFFFFFF  # 50 frames a second, as the stream goes


def stream(link, frames, keyup, seq):
    """frames of 160 samples as ADPCM datagrams at 20 ms; returns the next sequence number"""
    coder = usrp_client.adpcm.Coder()
    t = time.monotonic()
    for f in frames:
        send(link, usrp_client.pack(seq, keyup, f, coder))
        seq += 1
        sent_seq[0] = seq
        t += 0.02
        time.sleep(max(0.0, t - time.monotonic()))
    return seq


@pytest.mark.feature("usrp_serial")
def test_usrp_serial_auto(radio, link):
    need_serial(radio)
    radio.go_home()
    time.sleep(2.5)                                 # any earlier host has gone
    before = counters(link)
    assert before["usrp.serial"] == 0, before
    # A KISS frame: KISS's, not a datagram. TXDELAY (command 1), which the radio ignores: a data frame would transmit
    link.s.write(bytes([bridge.END, 0x01, 0x32, bridge.END]))
    time.sleep(0.1)
    mid = counters(link)
    assert delta(before, mid, "usrp.frames", "usrp.serial_frames", "usrp.serial_other") == \
        {"usrp.frames": 0, "usrp.serial_frames": 0, "usrp.serial_other": 1}, mid
    assert mid["usrp.serial"] == 0

    tone = usrp_client.tone_frames(1000, 0.5)       # 25 frames
    seq = stream(link, tone, False, first_seq())
    send(link, usrp_client.pack(seq, False, tone[0]))   # PCM, 352 bytes: more than the receive buffer
    # A USRP frame with a bad escape, written as is (send() would escape it)
    link.s.write(bytes([bridge.END]) + b"USRP" + bytes([bridge.ESC, 0x01, bridge.END]))
    time.sleep(0.2)
    after = counters(link)
    d = delta(mid, after, "usrp.voice", "usrp.keys", "usrp.serial_bad", "usrp.serial_starts")
    assert after["usrp.serial_other"] == mid["usrp.serial_other"], after
    print("\nusrp serial:", d)
    assert d["usrp.voice"] == 25, f"25 ADPCM voice frames sent, the radio took {d['usrp.voice']}"
    assert d["usrp.serial_bad"] == 2, f"the PCM frame and the bad escape: serial_bad +{d['usrp.serial_bad']}"
    assert d["usrp.keys"] == 0 and link.view(["core"]).get("state") != "tx", d
    assert d["usrp.serial_starts"] == 1 and after["usrp.serial"] == 1, d
    # Silence from the host: the radio stops serving it by itself
    time.sleep(2.5)
    end = counters(link)
    assert end["usrp.serial"] == 0, end
    assert end["usrp.serial_idle_ends"] == after["usrp.serial_idle_ends"] + 1, end


@pytest.mark.feature("usrp_serial")
@pytest.mark.radio_tx
@pytest.mark.bench_service
@pytest.mark.bench_modem
def test_usrp_serial_dmr_tx(radio, link, sdr_bench, pytestconfig):
    need_serial(radio)
    mhz, cc = rig(pytestconfig, "dmr-freq"), rig(pytestconfig, "dmr-cc")
    radio.find_channel(round(mhz * 1e6), "dmr")
    radio.lowest_power()
    own = int(link.view(["dmr"])["dmr.own_id"])
    if own == 0:
        skip("state", "the radio has no DMR ID (dmr.own_id=0)")
    before = counters(link)
    seq = first_seq()
    try:
        with sdr_bench.lease():
            lis = sdr_bench.listen_start(mhz, cc, seconds=8)
            time.sleep(1.0)
            seq = stream(link, usrp_client.tone_frames(1000, 3.0, peak=8000), True, seq)
            seq = stream(link, [None] * 3, False, seq)  # keyup 0
            radio.wait_for(lambda v: v.get("state") != "tx", 3, what="unkeyed by keyup 0")
            heard = sdr_bench.listen_result(lis)
        after = counters(link)
    finally:
        stream(link, [None, None], False, sent_seq[0])  # keyup 0 again, numbered after whatever went out above
    calls = [r for r in heard if "call" in r]
    print("\nbench heard:", calls)
    print("usrp:", " ".join(f"{k}={before.get(k)}->{after[k]}" for k in sorted(after)))
    assert after["usrp.ptt_downs"] - before["usrp.ptt_downs"] == 1, after
    assert after["mux.tx_blocks"] > before["mux.tx_blocks"], "no DMR block took the host's audio"
    assert len(calls) == 1, f"the bench heard {len(calls)} calls, expected 1"
    k = calls[0]
    assert k.get("src") == own and k.get("ended") == "terminator", k
    voiced = k.get("ambe_frames", 0) - k.get("ambe_silence_frames", 0)
    assert voiced > 50, f"{voiced} AMBE frames with voice in them: the host's audio didn't reach the encoder ({k})"
