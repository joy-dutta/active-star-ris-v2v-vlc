"""Run the released exact allocator against the framed optical channel."""

from collections import Counter, defaultdict
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import math
import random

from sumo_poc import optics, residual_benchmark as benchmark, validate

from optical_channel import probability, segments_from_ticks, trial


@dataclass(frozen=True)
class Policy:
    name: str
    predictor: object
    margin: float
    tau: float | None = None


def payload_rng(*key):
    return int.from_bytes(hashlib.blake2s(repr(key).encode(), digest_size=8).digest(), "big")


class FrameBank:
    def __init__(self, wire):
        self.wire = wire

    @lru_cache(maxsize=16000)
    def frame_at(self, layout, seed, scenario, now):
        payload = self.wire.data_payload(layout, seed, scenario, now)
        signed = self.wire.signed("tx", payload)
        frame = self.wire.frame(signed, (seed + round(now * 10)) % 256)
        return payload, signed, frame


def eligible_release_indices(episode):
    return [i for i in range(validate.WARMUP, len(episode.samples) - 1)
            if episode.samples[i].eligibility and (i - validate.WARMUP) % 2 == 0]


def attempts_for(episode, index, frame, wire):
    release = episode.samples[index].time
    airtime = len(frame) / wire.chip_rate
    for j in (index, index + 1):
        start = max(episode.samples[j].time, release + wire.sign_seconds)
        if j % benchmark.CADENCE == 0:
            start += validate.PILOT_AIRTIME
        if start + airtime + wire.verify_seconds <= release + validate.DEADLINE + 1e-8:
            yield j, start


@lru_cache(maxsize=200000)
def score_probability(nchips, segments, snr_scale):
    # Expected-rate proxy assumes the FEC-protected header passes. Actual
    # replay separately decodes header and payload under sampled chip errors.
    return probability(nchips, segments, snr_scale=snr_scale, perfect_header=True)


def score_drive(drive, policy, config, frames, *, sampled, snr_scale):
    episode = drive.episode
    wire = frames.wire
    eligible = [i for i in range(validate.WARMUP, len(episode.samples) - 1)
                if episode.samples[i].eligibility]
    releases = eligible_release_indices(episode)
    needed = set(eligible) | {i + 1 for i in releases}
    settings = []
    snr = []
    for i, sample in enumerate(episode.samples):
        action = None
        if i >= benchmark.DELAY and i in needed:
            estimate = drive.estimates[i - benchmark.DELAY]
            modeled = validate.estimates_for(estimate, policy.predictor, policy.name, policy.margin)
            action = validate.choose(modeled, config, benchmark.CAP)
        if action:
            assert action.m_r + action.m_t <= config.max_elements
            assert max(action.beta_r, action.beta_t) <= config.max_gain
        settings.append(action)
        snr.append(validate.snrs(sample.truth, action))
    costs = [optics.action_cost(settings[i], config) if settings[i] else 0. for i in eligible]
    counters = Counter()
    packets = []
    for index in releases:
        release = episode.samples[index].time
        payload, signed, frame = frames.frame_at(episode.layout, episode.seed, episode.scenario, release)
        remaining_failure = [1., 1.]
        good = [False, False]
        eligible_attempts = list(attempts_for(episode, index, frame, wire))
        for j, start in eligible_attempts:
            for side in (0, 1):
                timeline = [(episode.samples[k].time, snr[k][side])
                            for k in range(j, min(j + 3, len(snr)))]
                intervals = tuple(segments_from_ticks(frame, start, samples=timeline, tick_s=validate.DT))
                modeled = score_probability(len(frame), intervals, snr_scale)
                remaining_failure[side] *= 1. - modeled
                if not sampled or good[side] or modeled == 0.:
                    continue
                seed = payload_rng("standard-frame", episode.layout, episode.scenario, episode.seed,
                                   round(release, 5), j - index, side)
                result = trial(frame, intervals, seed, snr_scale=snr_scale)
                counters["decode_attempts"] += 1
                if result.delivered:
                    # Decoder output, signer and application bytes must all match.
                    verified_at = start + len(frame) / wire.chip_rate + wire.verify_seconds
                    if result.payload == signed and wire.authenticates("tx", result.payload, payload, when=verified_at):
                        good[side] = True
                        counters["verified_frames"] += 1
                    else:
                        counters["security_rejections"] += 1
        expected = [1. - failure for failure in remaining_failure]
        packets.append(dict(seed=episode.seed, scenario=episode.scenario, release_s=release,
                            method=policy.name, attempts=len(eligible_attempts),
                            r_verified=int(good[0]) if sampled else None,
                            t_verified=int(good[1]) if sampled else None,
                            joint_verified=int(all(good)) if sampled else None,
                            expected_header_ideal=math.prod(expected),
                            blocked_at_release=int(not all((episode.samples[index].truth.r.available,
                                                           episode.samples[index].truth.t.available)))))
    run = dict(seed=episode.seed, scenario=episode.scenario, method=policy.name,
               cost_sum=sum(costs), cost_samples=len(costs), **counters)
    return packets, run


def run_policy(drives, policy, config, frames, *, sampled=False, snr_scale=1.):
    chosen = policy.predictor
    if not isinstance(chosen, benchmark.CachedModel):
        chosen = benchmark.cache_models({policy.name: chosen},
                                        [d.estimates for d in drives])[policy.name]
    policy = Policy(policy.name, chosen, policy.margin, policy.tau)
    packets, runs = [], []
    for drive in drives:
        messages, counters = score_drive(drive, policy, config, frames, sampled=sampled, snr_scale=snr_scale)
        packets.extend(messages)
        runs.append(counters)
    return packets, runs


def summary(packets, counters):
    keys = {(r["seed"], r["scenario"], r["release_s"]) for r in packets}
    assert len(keys) == len(packets)
    n = len(packets)
    assert n > 0
    result = dict(packets=n, seeds=len({r["seed"] for r in packets}),
                  expected_header_ideal=sum(r["expected_header_ideal"] for r in packets) / n,
                  mean_panel_cost=sum(r["cost_sum"] for r in counters) / sum(r["cost_samples"] for r in counters))
    if packets[0]["joint_verified"] is not None:
        result["both_verified"] = sum(r["joint_verified"] for r in packets)
        result["joint_verified_rate"] = result["both_verified"] / n
        result["a_verified_rate"] = sum(r["r_verified"] for r in packets) / n
        result["b_verified_rate"] = sum(r["t_verified"] for r in packets) / n
    return result


def cluster_difference(first, second, field, *, counter=False):
    by_seed = defaultdict(lambda: [0., 0])
    if counter:
        right = {(r["seed"], r["scenario"]): r for r in second}
        assert len(first) == len(second) == len(right)
        for r in first:
            b = right[(r["seed"], r["scenario"])]
            assert r["cost_samples"] == b["cost_samples"]
            by_seed[r["seed"]][0] += r[field] - b[field]
            by_seed[r["seed"]][1] += r["cost_samples"]
    else:
        right = {(r["seed"], r["scenario"], r["release_s"]): r[field] for r in second}
        assert len(first) == len(second) == len(right)
        for a in first:
            b = right[(a["seed"], a["scenario"], a["release_s"])]
            by_seed[a["seed"]][0] += a[field] - b
            by_seed[a["seed"]][1] += 1
    clusters = list(by_seed.values())
    rng = random.Random(73105)
    draws = []
    for _ in range(4000):
        rows = rng.choices(clusters, k=len(clusters))
        draws.append(sum(d for d, _ in rows) / sum(n for _, n in rows))
    draws.sort()
    return (sum(d for d, _ in clusters) / sum(n for _, n in clusters), draws[99], draws[3899])
