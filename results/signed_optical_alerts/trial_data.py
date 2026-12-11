"""Build the same optical states as the released study and apply returned pilots."""

from dataclasses import dataclass, replace
from pathlib import Path
import csv
import math

from sumo_poc import residual_benchmark as benchmark, validate
from sumo_poc.compact_signalized.glare_estimates import make_replay
from sumo_poc.compact_signalized.study_controller import make_episodes
from sumo_poc.compact_signalized.study_optics import poses_at


@dataclass
class Drive:
    suite: str
    split: str
    episode: object
    estimates: list
    poses: list


def load_drives(out, suite, split, sunlight, config):
    indexed_dir = {"motion": "motion", "primary": "daylight", "confirmation": "confirmation"}
    folder = out / indexed_dir[suite]
    if suite == "motion":
        episodes, estimates = make_episodes(folder, split, config)
    else:
        replay = make_replay(folder, split, sunlight, config)
        episodes, estimates = replay.episodes, replay.estimates["solar"]
    with (folder / "traffic_index.csv").open(newline="", encoding="utf-8") as file:
        routes = {(int(row["seed"]), row["case"]): row["fcd"]
                  for row in csv.DictReader(file) if row["split"] == split}
    for episode, estimates_for_drive in zip(episodes, estimates, strict=True):
        route = routes[(episode.seed, episode.scenario)]
        trace = list(poses_at(folder, route))
        for (t, _), sample in zip(trace, episode.samples, strict=True):
            assert math.isclose(t, sample.time, abs_tol=1e-8)
        yield Drive(suite, split, episode, estimates_for_drive, [row[1] for row in trace])


def apply_radio_feedback(drive, wire, feedback_pair, *, load, counters):
    """Use only verified reports that have reached the controller's sampling time.

    The signed measurement is a quantized log-SNR residual relative to the
    reference used for the scheduled probe. Censored measurements send no report.
    A receiver and the controller are assumed to know that probe's reference.
    """
    pending = [[], []]
    episode = drive.episode
    last_sample = len(episode.samples)
    for k in range(0, last_sample - 1, benchmark.CADENCE):
        time = episode.samples[k].time
        requests, distances = [], []
        for feature, vehicle in zip(drive.estimates[k + 1].inputs, ("r", "t"), strict=True):
            assert math.isclose(feature.pilot_age_s, validate.DT, abs_tol=1e-8)
            counters["pilot_opportunities"] += 1
            pose = drive.poses[k][vehicle]
            panel_x, panel_y, _ = episode.scene.panel_xyz
            distances.append(math.hypot(pose.x - panel_x, pose.y - panel_y))
            if not feature.pilot_valid:
                counters["pilot_unobserved"] += 1
                requests.append(None)
                continue
            payload = wire.pilot_payload(episode, vehicle, time, feature.pilot_log_ratio)
            signed = wire.signed(vehicle, payload)
            requests.append((vehicle, payload, signed))
        ready = validate.PILOT_AIRTIME + wire.sign_seconds
        outcomes = feedback_pair(drive.suite, episode.seed, episode.scenario, time,
                                 tuple(len(req[2]) if req else None for req in requests),
                                 tuple(distances), ready_delays_s=(ready, ready), load=load)
        for side, (request, outcome) in enumerate(zip(requests, outcomes, strict=True)):
            if request is None:
                continue
            vehicle, payload, signed = request
            counters["radio_reports_sent"] += 1
            if not outcome.delivered:
                counters["radio_reports_lost"] += 1
                counters[f"radio_loss_{outcome.reason}"] += 1
                continue
            arrival = outcome.arrival_s + wire.verify_seconds
            if not wire.authenticates(vehicle, signed, payload, when=arrival):
                counters["radio_reports_rejected"] += 1
                continue
            pending[side].append((arrival, time, wire.pilot_value(payload)))
            counters["radio_reports_verified"] += 1
            counters["radio_reports_delay_sum_s"] += arrival - time
            counters["radio_reports_miss_next_tick"] += int(arrival > time + validate.DT + 1e-8)
    for queue in pending:
        queue.sort()
    recently = [None, None]
    next_index = [0, 0]
    result = []
    for sample, estimate in zip(episode.samples, drive.estimates, strict=True):
        now = sample.time
        inputs = []
        for side, features in enumerate(estimate.inputs):
            queue = pending[side]
            while next_index[side] < len(queue) and queue[next_index[side]][0] <= now + 1e-8:
                report = queue[next_index[side]]
                if recently[side] is None or report[1] > recently[side][1]:
                    recently[side] = report
                next_index[side] += 1
            report = recently[side]
            age = max(0., now - report[1]) if report else 0.
            valid = report is not None and age <= wire.feedback_ttl_s + 1e-8
            inputs.append(replace(features, pilot_valid=valid,
                                  pilot_age_s=age if valid else 0.,
                                  pilot_log_ratio=report[2] if valid else 0.))
        result.append(replace(estimate, inputs=tuple(inputs)))
    return replace(drive, estimates=result)
