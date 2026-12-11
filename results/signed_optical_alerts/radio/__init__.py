"""Deterministic reverse radio profile on the STAR-RIS pilot opportunities."""

from collections import deque
from dataclasses import dataclass
import hashlib
import math
import random


C_M_S = 299_792_458
FREQUENCY_HZ = 5_890_000_000
BITRATE_BPS = 6_000_000
TX_MW = 20
NOISE_DBM = -98
DECODE_SNR_DB = 10
SLOT_US = 13
SIFS_US = 32
AIFSN = 3  # AC_VI, with user priority 5 in the DAOWS Study adapter.
AIFS_US = SIFS_US + AIFSN * SLOT_US
CW_MIN = 7
PREAMBLE_AND_SIGNAL_US = 40
SYMBOL_US = 8
BITS_PER_DATA_SYMBOL = 48
TRANSPORT_BYTES = 16
MAC_BYTES = 34
BACKGROUND_BYTES = 300
LOAD_PPS = {"reference": 0, "loaded": 300}
PREROLL_US = 12_000
ACCESS_LIMIT_US = 100_000


@dataclass(frozen=True)
class Outcome:
    delivered: bool
    arrival_s: float | None
    delay_s: float | None
    reason: str
    report_bytes: int | None
    phy_airtime_s: float | None
    received_dbm: float | None
    backoff_slots: int | None
    tx_start_s: float | None


@dataclass
class _Frame:
    node: int
    ready_us: int
    airtime_us: int
    slots: int


def airtime_us(report_bytes, *, background=False):
    """Whole OFDM frame duration with service/tail and rounded data symbols."""
    if not isinstance(report_bytes, int) or not 1 <= report_bytes <= 1200:
        raise ValueError("profile supports one frame with 1–1200 payload bytes")
    psdu = report_bytes + MAC_BYTES + (0 if background else TRANSPORT_BYTES)
    bits = 16 + 8 * psdu + 6
    symbols = (bits + BITS_PER_DATA_SYMBOL - 1) // BITS_PER_DATA_SYMBOL
    return PREAMBLE_AND_SIGNAL_US + SYMBOL_US * symbols


def _rng(*fields):
    seed = hashlib.blake2b(repr(fields).encode(), digest_size=16).digest()
    return random.Random(int.from_bytes(seed, "big"))


def _next_slot(ready_us, contention_us):
    return max(0, (ready_us - contention_us + SLOT_US - 1) // SLOT_US)


def _received_dbm(distance_m, attenuation_db):
    # Free-space reference loss at 1 m and exponent 2, with isotropic antennas.
    distance_m = max(1.0, distance_m)
    loss = 20 * math.log10(4 * math.pi * FREQUENCY_HZ * distance_m / C_M_S)
    return 10 * math.log10(TX_MW) - loss - attenuation_db


def feedback_pair(
    suite,
    seed,
    scenario,
    pilot_time_s,
    report_bytes,
    distances_m,
    *,
    ready_delays_s=(0.0, 0.0),
    load="reference",
    attenuation_db=(0.0, 0.0),
):
    """Simulate one opportunity, returning A and B outcomes in that order.

    A None byte count means the application did not offer that report. Radio
    delivery is before SignedData verification. The access window resets at
    each opportunity, with stationary-rate background preroll when enabled.
    """
    if any(len(value) != 2 for value in (report_bytes, distances_m, ready_delays_s, attenuation_db)):
        raise ValueError("one pair of reporter values in A, B order is required")
    if load not in LOAD_PPS:
        raise ValueError("unknown traffic load")
    if not math.isfinite(pilot_time_s):
        raise ValueError("pilot time must be finite")
    if any(not math.isfinite(x) or x < 0 for x in ready_delays_s):
        raise ValueError("report readiness delays must be finite and nonnegative")
    if any(not math.isfinite(x) or x < 0 for x in attenuation_db):
        raise ValueError("extra path attenuation must be finite and nonnegative")
    if any(n is not None and (d is None or not math.isfinite(d) or d <= 0)
           for n, d in zip(report_bytes, distances_m)):
        raise ValueError("reports require a positive, finite path length")

    key = (suite, int(seed), scenario, round(pilot_time_s * 1_000_000))
    slots = tuple(_rng(*key, "report-backoff", index).randint(0, CW_MIN) for index in (0, 1))
    lengths = tuple(None if n is None else airtime_us(n) for n in report_bytes)
    rx_power = tuple(
        None if n is None else _received_dbm(d, extra)
        for n, d, extra in zip(report_bytes, distances_m, attenuation_db)
    )
    report_frames = [
        _Frame(index, math.ceil(ready_delays_s[index] * 1_000_000), lengths[index], slots[index])
        for index, size in enumerate(report_bytes)
        if size is not None
    ]
    results = [
        Outcome(False, None, None, "no_report" if size is None else "access_timeout",
                size, None if lengths[index] is None else lengths[index] / 1_000_000,
                rx_power[index], None if size is None else slots[index], None)
        for index, size in enumerate(report_bytes)
    ]
    if not report_frames:
        return tuple(results)

    offered = list(report_frames)
    rate = LOAD_PPS[load]
    if rate:
        background_rng = _rng(*key, "background")
        at_us = -PREROLL_US
        background_airtime = airtime_us(BACKGROUND_BYTES, background=True)
        while True:
            at_us += background_rng.expovariate(rate) * 1_000_000
            if at_us >= ACCESS_LIMIT_US:
                break
            offered.append(_Frame(2, math.ceil(at_us), background_airtime,
                                  background_rng.randint(0, CW_MIN)))

    waiting = deque(sorted(offered, key=lambda frame: (frame.ready_us, frame.node)))
    queues = tuple(deque() for _ in range(3))
    idle_since = -PREROLL_US
    reports_pending = len(report_frames)
    while reports_pending and (waiting or any(queues)):
        while waiting and waiting[0].ready_us <= idle_since:
            frame = waiting.popleft()
            queues[frame.node].append(frame)
        if not any(queues):
            frame = waiting.popleft()
            queues[frame.node].append(frame)
        contenders = [q[0] for q in queues if q]
        contention_us = idle_since + AIFS_US
        starts = {
            frame.node: contention_us + (_next_slot(frame.ready_us, contention_us) + frame.slots) * SLOT_US
            for frame in contenders
        }
        first = min(starts.values())
        if waiting and waiting[0].ready_us <= first:
            frame = waiting.popleft()
            queues[frame.node].append(frame)
            continue
        if first >= ACCESS_LIMIT_US:
            break
        busy = [frame for frame in contenders if starts[frame.node] == first]
        collide = len(busy) > 1
        for frame in contenders:
            if starts[frame.node] > first:
                begin = contention_us + _next_slot(frame.ready_us, contention_us) * SLOT_US
                decremented = max(0, (first - begin) // SLOT_US)
                frame.slots -= decremented
                continue
            queues[frame.node].popleft()
            index = frame.node
            if index == 2:
                continue
            reports_pending -= 1
            good = rx_power[index] - NOISE_DBM >= DECODE_SNR_DB
            success = not collide and good
            delay = (first + frame.airtime_us) / 1_000_000 + distances_m[index] / C_M_S
            reason = "collision" if collide else ("delivered" if good else "snr_threshold")
            results[index] = Outcome(
                success, pilot_time_s + delay if success else None, delay if success else None,
                reason, report_bytes[index], frame.airtime_us / 1_000_000, rx_power[index],
                slots[index], pilot_time_s + first / 1_000_000,
            )
        idle_since = first + max(frame.airtime_us for frame in busy)
    return tuple(results)
