"""Host tests for packed-UDP WAN SIL (no ROS, no tc/netem)."""

from __future__ import annotations

import socket
import sys
import time
from pathlib import Path

import pytest

_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(_SCRIPTS))

from sil_udp_emu import GilbertElliott, UdpWanEmu, send_control  # noqa: E402


def test_delay_is_applied():
    emu = UdpWanEmu(("127.0.0.1", 0), ("127.0.0.1", 9), delay_ms=40.0, jitter_ms=0.0, loss=0.0, bind_listen=False)
    try:
        t0 = 1000.0
        emu.ingest(b"CUAS", now=t0)
        assert emu.pop_ready(now=t0 + 0.020) == []
        got = emu.pop_ready(now=t0 + 0.041)
        assert got == [b"CUAS"]
        assert emu.stats.sent == 1
        assert emu.stats.dropped == 0
    finally:
        emu.stop()


def test_bernoulli_loss_drops_all_at_one():
    emu = UdpWanEmu(("127.0.0.1", 0), ("127.0.0.1", 9), delay_ms=0.0, jitter_ms=0.0, loss=1.0, bind_listen=False)
    try:
        for i in range(20):
            emu.ingest(bytes([i]), now=1.0 + 0.05 * i)
        assert emu.pop_ready(now=2.0) == []
        assert emu.stats.dropped == 20
        assert emu.stats.sent == 0
    finally:
        emu.stop()


def test_blackout_then_restore():
    emu = UdpWanEmu(("127.0.0.1", 0), ("127.0.0.1", 9), delay_ms=0.0, jitter_ms=0.0, loss=0.0, bind_listen=False)
    try:
        emu.ingest(b"a", now=1.0)
        assert emu.pop_ready(now=1.0) == [b"a"]
        emu._blackout_until = 10.5  # noqa: SLF001 — pin SIL timer without wall clock
        emu.ingest(b"b", now=10.2)
        emu.ingest(b"c", now=10.6)
        got = emu.pop_ready(now=11.0)
        assert b"b" not in got
        assert got == [b"c"]
        assert emu.stats.blackout == 1
    finally:
        emu.stop()


def test_gilbert_elliott_stays_bad_when_p_exit_zero():
    rng = __import__("random").Random(0)
    ge = GilbertElliott(p_enter=1.0, p_exit=0.0, rng=rng)
    drops = [ge.drop() for _ in range(16)]
    assert drops[0] is True
    assert all(drops)


def test_reorder_delivers_later_seq_first():
    emu = UdpWanEmu(
        ("127.0.0.1", 0),
        ("127.0.0.1", 9),
        delay_ms=10.0,
        jitter_ms=0.0,
        loss=0.0,
        reorder_rate=0.0,
        preserve_order=False,
        bind_listen=False,
        seed=0,
    )
    try:
        emu.reorder_rate = 1.0
        emu.ingest(b"first", now=1.0)  # +10 ms delay + 20 ms reorder hold
        emu.reorder_rate = 0.0
        emu.ingest(b"second", now=1.001)  # +10 ms only
        early = emu.pop_ready(now=1.015)
        assert early == [b"second"]
        late = emu.pop_ready(now=1.040)
        assert late == [b"first"]
        assert emu.stats.reordered >= 1
    finally:
        emu.stop()


def test_live_udp_delay_and_control_blackout():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(0.8)
    dest = rx.getsockname()
    listen_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listen_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listen_sock.bind(("127.0.0.1", 0))
    listen = listen_sock.getsockname()
    listen_sock.close()
    ctrl_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ctrl_sock.bind(("127.0.0.1", 0))
    control_port = ctrl_sock.getsockname()[1]
    ctrl_sock.close()

    emu = UdpWanEmu(
        listen,
        dest,
        delay_ms=25.0,
        jitter_ms=0.0,
        loss=0.0,
        reorder_rate=0.0,
        control_port=control_port,
        seed=1,
    )
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        emu.start()
        t0 = time.monotonic()
        tx.sendto(b"CUAS-DELAY", listen)
        data, _ = rx.recvfrom(64)
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        assert data == b"CUAS-DELAY"
        assert 15.0 <= elapsed_ms <= 120.0

        send_control(control_port, "BURST 0.35")
        deadline = time.monotonic() + 0.2
        while emu.stats.control < 1 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert emu.stats.control >= 1
        tx.sendto(b"CUAS-DROP", listen)
        rx.settimeout(0.15)
        with pytest.raises(socket.timeout):
            rx.recvfrom(64)
        time.sleep(0.25)
        tx.sendto(b"CUAS-BACK", listen)
        rx.settimeout(0.5)
        data, _ = rx.recvfrom(64)
        assert data == b"CUAS-BACK"
    finally:
        tx.close()
        rx.close()
        emu.stop()
