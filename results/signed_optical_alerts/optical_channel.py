"""PHY I broadcast on the STAR-RIS normalized Gaussian IM/DD link.

This is a known chip phase, hard decision model. The main calibration sets
the chip decision SNR equal to the normalized SNR used by the original OOK
replay. Use snr_scale to check alternative transfers. The normalized SNR has
no measured noise spectral density, so slower chips do not automatically
receive an integration gain. A physically blocked segment fails the frame.
"""

from __future__ import annotations

from bisect import bisect_right
from collections.abc import Sequence
from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np


CHIP_RATE = 200_000
# DAOWS selected broadcast PHY: 64 fast-lock chips + four 15-chip patterns,
# and 118 terminated, rate-1/4 coded header bits with Manchester coding.
PREAMBLE_CHIPS = 124
HEADER_CHIPS = 944
BODY_START = PREAMBLE_CHIPS + HEADER_CHIPS
SNRTicks = Sequence[tuple[float, float]]
SNRSegments = Sequence[tuple[int, float]]


@dataclass(frozen=True)
class FrameOutcome:
    probability: float
    delivered: bool
    payload: bytes | None
    airtime_s: float
    preamble_ok: bool
    header_ok: bool
    sequence: int | None = None


def _phy_codec():
    from daows_parts import phy_i

    if (phy_i.CLOCK, len(phy_i.PREAMBLE), phy_i.HEADER_CHIPS) != (
        CHIP_RATE, PREAMBLE_CHIPS, HEADER_CHIPS
    ):
        raise ValueError("Expected the DAOWS PHY I broadcast profile")
    return phy_i


def _frame_chips(frame: bytes | int) -> int:
    nchips = frame if isinstance(frame, int) else len(frame)
    if nchips < BODY_START + 16 * 6 or (nchips - BODY_START) % 16:
        raise ValueError("Invalid PHY I frame length")
    return nchips


def segments_from_ticks(
    frame: bytes | int,
    frame_start_s: float,
    samples: SNRTicks,
    tick_s: float = 0.1,
) -> list[tuple[int, float]]:
    """Assign each chip midpoint to the SUMO sample active at that instant.

    Each observation represents the interval beginning at its timestamp. A
    caller must supply every sample the frame intersects. The receiver and
    setting are externally assigned, so call this for each receiver/policy.
    """
    nchips = _frame_chips(frame)
    if not samples or not math.isfinite(tick_s) or tick_s <= 0:
        raise ValueError("An SNR sample and positive tick width are required")
    if not math.isfinite(frame_start_s):
        raise ValueError("The frame time must be finite")

    starts = [start for start, _ in samples]
    if not all(math.isfinite(start) for start in starts):
        raise ValueError("The SNR sample times must be finite")
    if any(abs(right - left - tick_s) > 1e-8 for left, right in zip(starts, starts[1:])):
        raise ValueError("SNR samples must be contiguous and equally spaced")

    first_chip_s = frame_start_s + 0.5 / CHIP_RATE
    last_chip_s = frame_start_s + (nchips - 0.5) / CHIP_RATE
    i = bisect_right(starts, first_chip_s + 1e-12) - 1
    if i < 0 or last_chip_s >= starts[-1] + tick_s - 1e-12:
        raise ValueError("SNR samples do not cover the entire frame")

    segments = []
    begin = 0
    while begin < nchips:
        stop_s = starts[i + 1] if i + 1 < len(starts) else starts[i] + tick_s
        stop = min(nchips, math.ceil((stop_s - frame_start_s) * CHIP_RATE - 0.5 - 1e-8))
        if stop > begin:
            segments.append((stop - begin, samples[i][1]))
            begin = stop
        i += 1
    return segments


def _error_profile(nchips: int, segments: SNRSegments, scale: float):
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("SNR scale must be positive and finite")
    profile = []
    begin = 0
    for count, snr in segments:
        if not isinstance(count, (int, np.integer)) or count <= 0 or not snr >= 0:
            raise ValueError("Every segment needs a positive chip count and nonnegative SNR")
        stop = begin + int(count)
        error = 0.5 * math.erfc(math.sqrt(scale * snr / 2))
        profile.append((begin, stop, error, snr == 0))
        begin = stop
    if begin != nchips:
        raise ValueError(f"SNR segments contain {begin} chips, expected {nchips}")
    return profile


def _clean_probability(profile, skip_header):
    log_probability = 0.0
    for begin, stop, error, blocked in profile:
        if blocked:
            return 0.0
        count = stop - begin
        if skip_header:
            count -= max(0, min(stop, BODY_START) - max(begin, PREAMBLE_CHIPS))
        log_probability += count * math.log1p(-error)
    return math.exp(log_probability)


def probability(
    frame: bytes | int,
    snr_segments: SNRSegments,
    *,
    snr_scale: float = 1.0,
    perfect_header: bool = True,
) -> float:
    """Deterministic bound for tuning an optical operating point.

    Require a clean acquisition pattern and an exact uncoded Manchester MAC
    body. With perfect_header=True, grant recovery of every corrupted header,
    which is the upper bound. Otherwise require every header chip to match,
    which is the lower bound. The held-out trial really decodes the header.
    """
    profile = _error_profile(_frame_chips(frame), snr_segments, snr_scale)
    return _clean_probability(profile, skip_header=perfect_header)


@lru_cache(maxsize=4096)
def _decode_cached(chips: bytes, band: int):
    try:
        return _phy_codec().decode_frame(chips, band)
    except ValueError:
        return None


def trial(
    frame: bytes,
    snr_segments: SNRSegments,
    seed: int,
    *,
    band: int = 0,
    snr_scale: float = 1.0,
) -> FrameOutcome:
    """Draw hard chip decisions and decode the actual broadcast bitstream.

    Reusing a seed for two policies gives the same per-chip uniform samples.
    Probability integrates preamble and payload errors analytically while
    retaining the sampled header decision. Each sampled success requires the
    receiver to recover exactly the encoded signed envelope and sequence.
    """
    nchips = _frame_chips(frame)
    airtime = nchips / CHIP_RATE
    profile = _error_profile(nchips, snr_segments, snr_scale)
    upper_bound = _clean_probability(profile, skip_header=True)
    if upper_bound == 0:
        return FrameOutcome(0.0, False, None, airtime, False, False)

    rng = np.random.default_rng(seed)
    uniforms = rng.random(nchips)
    errors = np.empty(nchips, dtype=np.bool_)
    for begin, stop, error, _ in profile:
        errors[begin:stop] = uniforms[begin:stop] < error

    transmitted = np.frombuffer(frame, dtype=np.uint8)
    observed = transmitted ^ errors
    clean = _decode_cached(frame, band)
    if clean is None:
        raise ValueError("The supplied waveform is not a valid DAOWS PHY I frame")

    preamble_ok = not bool(errors[:PREAMBLE_CHIPS].any())
    body_ok = not bool(errors[BODY_START:].any())
    header_ok = not bool(errors[PREAMBLE_CHIPS:BODY_START].any())
    if not header_ok:
        codec = _phy_codec()
        pairs = observed[PREAMBLE_CHIPS:BODY_START].reshape(-1, 2)
        bits = np.where(pairs[:, 0] != pairs[:, 1], pairs[:, 0], 2)
        try:
            header_ok = codec.decode_header(bits) == ((nchips - BODY_START) // 16, band)
        except ValueError:
            header_ok = False

    decoded = None
    if preamble_ok and header_ok and body_ok:
        decoded = _decode_cached(observed.tobytes(), band)
        if decoded != clean:
            raise RuntimeError("A predicted clean PHY I frame failed its decoder audit")
    return FrameOutcome(
        upper_bound if header_ok else 0.0,
        decoded is not None,
        decoded[1] if decoded is not None else None,
        airtime,
        preamble_ok,
        header_ok,
        decoded[0] if decoded is not None else None,
    )
