#!/usr/bin/env python3
"""Packed-UDP WAN SIL for the 10 km hop. Not live Silvus. Stdlib only — no tc/netem, no root.

Surveyed (2026-12-19):
  * udp-wan-proxy (Go): delay + jitter + naive / Gilbert-Elliott burst loss.
    FIFO packets + time heap so jitter does not invent reorder.
    https://github.com/mphe/udp-wan-proxy
  * network_emulator.py / link_proxy.py: pure-Python UDP proxies with delay,
    jitter, Bernoulli loss, Gilbert-Elliott, reorder, blackout.
  * netemu / pynetem / tcconfig: wrap `tc netem`. Need CAP_NET_ADMIN. Not CI.

This in-tree hop sits between `radio_bridge` TX and RX. Default profile is the
plan budget: one-way 20–40 ms, a few percent random loss, optional reorder.
A control datagram injects a timed blackout so onboard can prove COAST_UPLINK
on the packed path (not by muting radar on the ground).
"""

from __future__ import annotations

import argparse
import heapq
import random
import select
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Optional


def parse_hostport(s: str) -> tuple[str, int]:
    host, _, port = s.rpartition(":")
    if not host or not port:
        raise ValueError(f"expected host:port, got {s!r}")
    return host, int(port)


@dataclass
class GilbertElliott:
    """Two-state burst loss (udp-wan-proxy / GE). Start in GOOD.

    GOOD --p_enter--> BAD (drop every packet) --p_exit--> GOOD.
    Independent Bernoulli `loss` still applies in GOOD.
    """

    p_enter: float = 0.0
    p_exit: float = 0.5
    rng: random.Random = field(default_factory=random.Random)
    bad: bool = False

    def drop(self) -> bool:
        if self.p_enter <= 0.0 and not self.bad:
            return False
        if self.bad:
            if self.rng.random() < self.p_exit:
                self.bad = False
            else:
                return True
        elif self.rng.random() < self.p_enter:
            self.bad = True
            return True
        return False


@dataclass
class EmuStats:
    recv: int = 0
    sent: int = 0
    dropped: int = 0
    reordered: int = 0
    blackout: int = 0
    control: int = 0


class UdpWanEmu:
    """Unidirectional UDP proxy with delay / jitter / loss / reorder / blackout."""

    def __init__(
        self,
        listen: tuple[str, int],
        dest: tuple[str, int],
        delay_ms: float = 30.0,
        jitter_ms: float = 8.0,
        loss: float = 0.0,
        reorder_rate: float = 0.0,
        p_enter: float = 0.0,
        p_exit: float = 0.5,
        seed: Optional[int] = 1,
        control_port: Optional[int] = None,
        preserve_order: bool = True,
        bind_listen: bool = True,
    ) -> None:
        self.listen = listen
        self.dest = dest
        self.delay_ms = float(delay_ms)
        self.jitter_ms = float(jitter_ms)
        self.loss = min(1.0, max(0.0, float(loss)))
        self.reorder_rate = min(1.0, max(0.0, float(reorder_rate)))
        self.preserve_order = preserve_order
        self.control_port = control_port
        self.rng = random.Random(seed)
        self.ge = GilbertElliott(p_enter=p_enter, p_exit=p_exit, rng=self.rng)
        self.stats = EmuStats()
        self._blackout_until = 0.0
        self._q: list[tuple[float, int, bytes]] = []
        self._seq = 0
        self._last_due = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._ctrl: Optional[socket.socket] = None
        if bind_listen:
            self._sock.bind(listen)
        if control_port is not None:
            self._ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._ctrl.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._ctrl.bind(("127.0.0.1", int(control_port)))

    def blackout(self, duration_s: float) -> None:
        with self._lock:
            self._blackout_until = time.monotonic() + max(0.0, duration_s)

    def set_loss(self, p: float) -> None:
        with self._lock:
            self.loss = min(1.0, max(0.0, p))

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="sil_udp_emu", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._sock.close()
        if self._ctrl is not None:
            self._ctrl.close()

    def __enter__(self) -> "UdpWanEmu":
        self.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self.stop()

    def _should_drop(self, now: float) -> str:
        with self._lock:
            if now < self._blackout_until:
                self.stats.blackout += 1
                self.stats.dropped += 1
                return "blackout"
            loss = self.loss
        if self.ge.drop():
            with self._lock:
                self.stats.dropped += 1
            return "ge"
        if loss > 0.0 and self.rng.random() < loss:
            with self._lock:
                self.stats.dropped += 1
            return "bernoulli"
        return ""

    def _schedule(self, payload: bytes, now: float) -> None:
        jitter = self.rng.uniform(-self.jitter_ms, self.jitter_ms) if self.jitter_ms > 0 else 0.0
        delay_s = max(0.0, (self.delay_ms + jitter) / 1000.0)
        reordered = self.reorder_rate > 0.0 and self.rng.random() < self.reorder_rate
        if reordered:
            delay_s += max(0.02, 2.0 * self.jitter_ms / 1000.0)
        due = now + delay_s
        with self._lock:
            if self.preserve_order and not reordered:
                due = max(due, self._last_due)
                self._last_due = due
            if reordered:
                self.stats.reordered += 1
            self._seq += 1
            heapq.heappush(self._q, (due, self._seq, payload))

    def ingest(self, payload: bytes, now: Optional[float] = None) -> None:
        """Queue one datagram (tests can skip sockets)."""
        t = time.monotonic() if now is None else now
        with self._lock:
            self.stats.recv += 1
        if self._should_drop(t):
            return
        self._schedule(payload, t)

    def pop_ready(self, now: Optional[float] = None) -> list[bytes]:
        t = time.monotonic() if now is None else now
        out: list[bytes] = []
        with self._lock:
            while self._q and self._q[0][0] <= t:
                _, _, payload = heapq.heappop(self._q)
                out.append(payload)
                self.stats.sent += 1
        return out

    def _handle_control(self, data: bytes) -> None:
        line = data.decode("ascii", errors="ignore").strip().upper()
        with self._lock:
            self.stats.control += 1
        parts = line.split()
        if not parts:
            return
        cmd = parts[0]
        arg = parts[1] if len(parts) > 1 else ""
        if cmd == "BURST" and arg:
            self.blackout(float(arg))
        elif cmd == "LOSS" and arg:
            self.set_loss(float(arg))
        elif cmd == "DELAY" and arg:
            with self._lock:
                self.delay_ms = float(arg)
        elif cmd == "JITTER" and arg:
            with self._lock:
                self.jitter_ms = float(arg)
        elif cmd == "REORDER" and arg:
            with self._lock:
                self.reorder_rate = min(1.0, max(0.0, float(arg)))

    def _drain_send(self) -> None:
        for payload in self.pop_ready():
            try:
                self._sock.sendto(payload, self.dest)
            except OSError:
                pass

    def _loop(self) -> None:
        fds = [self._sock]
        if self._ctrl is not None:
            fds.append(self._ctrl)
        while not self._stop.is_set():
            readable, _, _ = select.select(fds, [], [], 0.001)
            now = time.monotonic()
            if self._sock in readable:
                try:
                    payload, _peer = self._sock.recvfrom(2048)
                except OSError:
                    payload = b""
                if payload:
                    self.ingest(payload, now)
            if self._ctrl is not None and self._ctrl in readable:
                try:
                    cdata, _cpeer = self._ctrl.recvfrom(256)
                except OSError:
                    cdata = b""
                if cdata:
                    self._handle_control(cdata)
            self._drain_send()


def send_control(port: int, msg: str, host: str = "127.0.0.1") -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.sendto(msg.encode("ascii"), (host, int(port)))
    finally:
        sock.close()


def main() -> int:
    p = argparse.ArgumentParser(description="Packed UDP delay/jitter/loss SIL (not Silvus)")
    p.add_argument("--listen", default="127.0.0.1:45310")
    p.add_argument("--dest", default="127.0.0.1:45311")
    p.add_argument("--delay-ms", type=float, default=30.0, help="10 km one-way budget mid (20–40 ms)")
    p.add_argument("--jitter-ms", type=float, default=8.0)
    p.add_argument("--loss", type=float, default=0.01)
    p.add_argument("--reorder", type=float, default=0.02)
    p.add_argument("--p-enter", type=float, default=0.0, help="Gilbert-Elliott enter-BAD probability")
    p.add_argument("--p-exit", type=float, default=0.5)
    p.add_argument("--control-port", type=int, default=45319)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--no-preserve-order", action="store_true")
    args, _unknown = p.parse_known_args()  # ignore --ros-args if launched as a Node
    emu = UdpWanEmu(
        listen=parse_hostport(args.listen),
        dest=parse_hostport(args.dest),
        delay_ms=args.delay_ms,
        jitter_ms=args.jitter_ms,
        loss=args.loss,
        reorder_rate=args.reorder,
        p_enter=args.p_enter,
        p_exit=args.p_exit,
        seed=args.seed,
        control_port=args.control_port,
        preserve_order=not args.no_preserve_order,
    )
    print(
        f"sil_udp_emu listen={args.listen} dest={args.dest} delay={args.delay_ms}ms "
        f"jitter={args.jitter_ms}ms loss={args.loss} reorder={args.reorder} "
        f"control={args.control_port} (packed UDP SIL, not Silvus)",
        flush=True,
    )
    emu.start()
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        emu.stop()
        print(
            f"sil_udp_emu stats recv={emu.stats.recv} sent={emu.stats.sent} "
            f"dropped={emu.stats.dropped} blackout={emu.stats.blackout} "
            f"reordered={emu.stats.reordered}",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
