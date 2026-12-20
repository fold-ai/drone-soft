"""Radar handoff over sil_udp_emu (10 km delay/jitter/loss). Not live Silvus.

Ground publishes packed TrackUpdate at the send epoch. The hop adds
delay/jitter/loss/reorder. Air latest-wins, drops stale, CV-predicts from
t_valid to the interceptor clock. Treating the datagram as 'now' is the
miss the ICD forbids.
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(_SCRIPTS))

from sil_udp_emu import UdpWanEmu  # noqa: E402

MAGIC = 0x43554153
VERSION = 1
FLAG_ENGAGE = 1
# Must match PackedTrackUpdate (pack(1), little-endian) — test_packed_track asserts 108.
_PACKED = struct.Struct("<IHHQIqq9f4B2f6f")
assert _PACKED.size == 108


def pack_track(
    *,
    track_id: int,
    seq: int,
    t_valid_s: float,
    t_sent_s: float,
    p: tuple[float, float, float],
    v: tuple[float, float, float],
    time_sync: int = 3,
    quality: int = 0,
) -> bytes:
    return _PACKED.pack(
        MAGIC,
        VERSION,
        FLAG_ENGAGE,
        track_id,
        seq,
        int(t_valid_s * 1e9),
        int(t_sent_s * 1e9),
        p[0],
        p[1],
        p[2],
        v[0],
        v[1],
        v[2],
        0.0,
        0.0,
        0.0,
        0,  # accel_valid
        quality,
        1,  # UAS
        time_sync,
        18.0,  # snr
        0.0,  # age_since_plot
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
    )


def unpack_track(buf: bytes) -> dict | None:
    if len(buf) != _PACKED.size:
        return None
    mag, ver, flags, tid, seq, t_valid_ns, t_sent_ns, *rest = _PACKED.unpack(buf)
    if mag != MAGIC or ver != VERSION:
        return None
    p = tuple(rest[0:3])
    v = tuple(rest[3:6])
    time_sync = rest[12]  # after 9 floats + 3 bytes (accel, quality, class)
    return {
        "track_id": tid,
        "seq": seq,
        "t_valid_s": t_valid_ns * 1e-9,
        "t_sent_s": t_sent_ns * 1e-9,
        "p": p,
        "v": v,
        "time_sync": time_sync,
        "flags": flags,
    }


def seq_newer(last: int, seq: int) -> bool:
    return int((seq - last) & 0xFFFFFFFF) < 0x80000000 and seq != last


def cv_predict(p: tuple[float, float, float], v: tuple[float, float, float], dt: float):
    if dt <= 0.0:
        return p
    return (p[0] + v[0] * dt, p[1] + v[1] * dt, p[2] + v[2] * dt)


class AirHandoff:
    def __init__(self, stale_s: float = 0.50) -> None:
        self.stale_s = stale_s
        self.last: dict | None = None

    def ingest(self, pkt: dict, t_recv: float) -> bool:
        if pkt["time_sync"] < 1:
            return False
        age = t_recv - pkt["t_valid_s"]
        if age > self.stale_s:
            return False
        if self.last is not None and not seq_newer(self.last["seq"], pkt["seq"]):
            return False
        pkt = dict(pkt)
        pkt["t_receive_s"] = t_recv
        pkt["uplink_latency_s"] = max(0.0, t_recv - pkt["t_sent_s"])
        self.last = pkt
        return True

    def state_at(self, t_now: float):
        if self.last is None:
            return None
        dt = t_now - self.last["t_valid_s"]
        if dt > self.stale_s:
            return None
        return cv_predict(self.last["p"], self.last["v"], max(dt, 0.0))


def _run_hop(delay_ms: float, jitter_ms: float, loss: float, reorder: float, seed: int = 1):
    """20 Hz CV target through the 10 km emu. Returns (pred_err, naive_err, stats, n_rx)."""
    p0 = (80.0, 0.0, -16.0)
    v = (-20.0, 0.0, 0.0)
    rate = 20.0
    dt = 1.0 / rate
    t0 = 10.0
    n = 40

    emu = UdpWanEmu(
        ("127.0.0.1", 0),
        ("127.0.0.1", 9),
        delay_ms=delay_ms,
        jitter_ms=jitter_ms,
        loss=loss,
        reorder_rate=reorder,
        preserve_order=reorder <= 0.0,
        bind_listen=False,
        seed=seed,
    )
    air = AirHandoff()
    pred_err = []
    naive_err = []
    try:
        for i in range(n):
            t_send = t0 + i * dt
            p = cv_predict(p0, v, t_send - t0)
            emu.ingest(pack_track(track_id=42, seq=i + 1, t_valid_s=t_send, t_sent_s=t_send, p=p, v=v), now=t_send)

        # Drain through the hop, including jitter tail.
        t_end = t0 + n * dt + 0.25
        t = t0
        while t <= t_end:
            for buf in emu.pop_ready(now=t):
                pkt = unpack_track(buf)
                assert pkt is not None
                if air.ingest(pkt, t):
                    pred = air.state_at(t)
                    truth = cv_predict(p0, v, t - t0)
                    if pred is not None:
                        pred_err.append(abs(pred[0] - truth[0]))
                        naive_err.append(abs(pkt["p"][0] - truth[0]))
            t += 0.005
    finally:
        emu.stop()
    return pred_err, naive_err, emu.stats, len(pred_err)


def test_silvus_delay_extrapolates_better_than_packet_as_now():
    pred_err, naive_err, stats, n_rx = _run_hop(delay_ms=30.0, jitter_ms=8.0, loss=0.0, reorder=0.02)
    assert n_rx >= 20, f"too few air updates: {n_rx} stats={stats}"
    mean_pred = sum(pred_err) / len(pred_err)
    mean_naive = sum(naive_err) / len(naive_err)
    # 20 m/s × 30 ms = 0.60 m if the datagram is treated as now.
    assert mean_naive > 0.35, f"expected uncompensated delay error, got {mean_naive:.3f} m"
    assert mean_pred < 0.12, f"handoff extrapolate too coarse: {mean_pred:.3f} m"
    assert mean_pred < 0.35 * mean_naive


def test_loss_does_not_poison_latest_wins():
    pred_err, naive_err, stats, n_rx = _run_hop(delay_ms=30.0, jitter_ms=0.0, loss=0.20, reorder=0.0, seed=3)
    assert stats.dropped >= 1
    assert n_rx >= 10
    mean_pred = sum(pred_err) / len(pred_err)
    assert mean_pred < 0.15


def test_stale_datagram_dropped():
    air = AirHandoff(stale_s=0.50)
    pkt = unpack_track(
        pack_track(track_id=42, seq=1, t_valid_s=1.0, t_sent_s=1.0, p=(0.0, 0.0, -8.0), v=(10.0, 0.0, 0.0))
    )
    assert pkt is not None
    assert air.ingest(pkt, 1.04) is True
    stale = unpack_track(
        pack_track(track_id=42, seq=2, t_valid_s=1.0, t_sent_s=1.0, p=(0.0, 0.0, -8.0), v=(10.0, 0.0, 0.0))
    )
    assert stale is not None
    assert air.ingest(stale, 1.60) is False
    assert air.last["seq"] == 1


def test_blackout_then_restore_through_emu():
    emu = UdpWanEmu(("127.0.0.1", 0), ("127.0.0.1", 9), delay_ms=0.0, jitter_ms=0.0, loss=0.0, bind_listen=False)
    air = AirHandoff()
    try:
        t = 5.0
        emu.ingest(pack_track(track_id=42, seq=1, t_valid_s=t, t_sent_s=t, p=(10.0, 0.0, -8.0), v=(-8.0, 0.0, 0.0)), now=t)
        got = emu.pop_ready(now=t)
        assert len(got) == 1
        assert air.ingest(unpack_track(got[0]), t)

        emu._blackout_until = 5.40  # noqa: SLF001 — pin SIL blackout without wall clock
        emu.ingest(pack_track(track_id=42, seq=2, t_valid_s=5.10, t_sent_s=5.10, p=(9.2, 0.0, -8.0), v=(-8.0, 0.0, 0.0)), now=5.10)
        assert emu.pop_ready(now=5.20) == []

        emu.ingest(pack_track(track_id=42, seq=3, t_valid_s=5.50, t_sent_s=5.50, p=(6.0, 0.0, -8.0), v=(-8.0, 0.0, 0.0)), now=5.50)
        got = emu.pop_ready(now=5.50)
        assert len(got) == 1
        assert air.ingest(unpack_track(got[0]), 5.50)
        pred = air.state_at(5.50)
        assert pred is not None
        assert abs(pred[0] - 6.0) < 1e-6
    finally:
        emu.stop()
