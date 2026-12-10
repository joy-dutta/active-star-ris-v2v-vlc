"""Build causal pilot observations and score timed two-receiver messages."""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, replace
import hashlib
import math
import random

from . import optics, traffic, validation_optics as reference
from .validation_estimation import LinkFeatures, LinkMarginEstimator


DT = traffic.STEP_SECONDS
BRANCHES = ("r", "t")
METHODS = ("nominal", "pilot", "physical_no_pilot", "physical", "learned")
MARGINS = (-1.2, -0.75, -0.45, -0.25, -0.1, 0.0, 0.15, 0.3)
BITS = 2304  # 256-byte payload and 32-byte framing
BITRATE = 250_000
AIRTIME = BITS / BITRATE
DEADLINE = 0.15
FRAME_PER_TARGET = 0.10
PILOT_AIRTIME = 0.001
WARMUP = 5
LOG10 = math.log(10.0) / 10.0


def to_poses(frame):
    return {
        name: optics.VehiclePose(
            vehicle_id=name, x=v.x, y=v.y,
            heading_deg=(90 - math.degrees(v.heading)) % 360,
            length=v.length, width=v.width, height=v.height, speed=v.speed,
        )
        for name, v in frame.vehicles.items()
    }


def project(pose, delay):
    angle = math.radians(pose.heading_deg)
    return replace(pose, x=pose.x + delay * pose.speed * math.sin(angle),
                   y=pose.y + delay * pose.speed * math.cos(angle))


def seeded(*parts):
    return random.Random(int.from_bytes(hashlib.sha256(repr(parts).encode()).digest()[:8], "big"))


def receive_probability(snr):
    # Centered binary IM/DD OOK, equal-variance Gaussian electrical samples.
    # gamma is squared distance to decision threshold divided by noise variance.
    ber = 0.5 * math.erfc(math.sqrt(snr / 2))
    return math.exp(BITS * math.log1p(-ber))


def snr_threshold():
    lo, hi = 0.0, 100.0
    for _ in range(64):
        mid = (lo + hi) / 2
        if receive_probability(mid) < 1 - FRAME_PER_TARGET:
            lo = mid
        else:
            hi = mid
    return hi


def solver_config(elements):
    normal = replace(optics.DEFAULT_CONFIG, max_elements=elements,
                     reference_snr_a=0.065, reference_amp_b=0.001)
    # The old solver accepts a rate argument. Invert its monotone mapping to
    # encode the packet-derived SNR threshold exactly. Never score this rate.
    target = normal.bandwidth_mhz * math.log2(
        1 + optics.IMDD_SCALE * snr_threshold()) / 2
    return replace(normal, target_r_mbps=target, target_t_mbps=target)


@dataclass
class Sample:
    time: float
    eligibility: bool
    truth: optics.LinkPair
    observed: dict
    environment: optics.Conditions
    probe_innovations: tuple
    uniforms: tuple


@dataclass
class Episode:
    layout: str
    seed: int
    scenario: str
    scene: optics.Scene
    samples: list[Sample]


def choose_env(rng):
    return optics.Conditions(
        extinction=rng.uniform(0.0003, 0.009), ambient=rng.uniform(0.7, 2.6),
        lamp_scale=rng.uniform(0.8, 1.12), surface_scale=rng.uniform(0.64, 1.02),
    )


def snrs(pair, action):
    if action is None:
        return 0.0, 0.0
    return (optics.snr(pair.r, action.m_r, action.beta_r, action.passive),
            optics.snr(pair.t, action.m_t, action.beta_t, action.passive))


def collect(frames, layout, scene, seed, scenario, config):
    env_rng = seeded("environment", layout, seed)
    true_env = choose_env(env_rng)
    observed_env = optics.Conditions(
        extinction=max(0, true_env.extinction + env_rng.gauss(0, 0.0013)),
        ambient=max(0.25, true_env.ambient * math.exp(env_rng.gauss(0, 0.15))),
        lamp_scale=min(1.5, true_env.lamp_scale * math.exp(env_rng.gauss(0, 0.09))),
        surface_scale=min(1.5, true_env.surface_scale * math.exp(env_rng.gauss(0, 0.12))),
    )
    rng = seeded("dynamics", layout, seed)
    profile = reference.make_profile(layout, seed)
    probe = reference.pilot_action(config)
    poses = [to_poses(f) for f in frames]
    observed = []
    for state in poses:
        errors = {key: tuple(rng.gauss(0, sigma) for sigma in (0.3, 0.3, 1.5, 0.2))
                  for key in ("tx", "r", "t", "bus")}
        observed.append({
            key: replace(v, x=v.x + errors[key][0], y=v.y + errors[key][1],
                         heading_deg=(v.heading_deg + errors[key][2]) % 360,
                         speed=max(0.0, v.speed + errors[key][3]))
            for key, v in state.items()
        })
    samples = []
    for i, (f, state) in enumerate(zip(frames, poses)):
        # Pose reports are one SUMO tick old and the controller knows their age.
        previous = observed[max(0, i-1)]
        available_poses = {key: project(v, DT if i else 0) for key, v in previous.items()}
        tx, r, t = (state[key] for key in ("tx", "r", "t"))
        truth = reference.reference_pair(tx, r, t, state.values(), scene, true_env, profile, config)
        obs = reference.observe_pilot(truth, config, rng.gauss(0, 0.75), rng.gauss(0, 0.75))
        model = optics.channel_pair(
            available_poses["tx"], available_poses["r"], available_poses["t"],
            available_poses.values(), scene, observed_env, config=config,
        )
        innovation = tuple(
            None if db is None or nominal <= 0 else db * LOG10 - math.log(nominal)
            for db, nominal in zip((obs.r_db, obs.t_db), snrs(model, probe))
        )
        eligible = all(
            not optics.direct_clear(tx, other, state.values(), scene, static_only=True, config=config)
            for other in (r, t)
        )
        samples.append(Sample(f.time, eligible, truth, available_poses, observed_env,
                              innovation, (rng.random(), rng.random())))
    return Episode(layout, seed, scenario, scene, samples)


@dataclass
class Estimate:
    nominal: optics.LinkPair
    inputs: tuple[LinkFeatures, LinkFeatures]
    targets: tuple


def build_estimates(episode, delay, cadence, config):
    scene = episode.scene
    models, previous_pilot = [], None
    probe = reference.pilot_action(config)
    samples = episode.samples
    for index, sample in enumerate(samples):
        state = {name: project(v, delay * DT) for name, v in sample.observed.items()}
        tx, r, t = (state[key] for key in ("tx", "r", "t"))
        env = sample.environment
        nominal = optics.channel_pair(tx, r, t, state.values(), scene, env, config=config)
        # Pilot feedback itself takes one tick. A censored report clears the
        # last datum on its affected branch rather than inventing a value.
        if index > 0 and (index - 1) % cadence == 0:
            previous_pilot = index - 1
        inputs = []
        for j, vehicle in enumerate((r, t)):
            g = optics.hop_geometry(tx, vehicle, scene, config)
            innovation = (None if previous_pilot is None else
                          samples[previous_pilot].probe_innovations[j])
            inputs.append(LinkFeatures(
                g.tx_distance, g.rx_distance, g.tx_cos, g.rx_cos,
                g.panel_entry_cos, g.panel_exit_cos, env.ambient, env.extinction,
                env.lamp_scale, env.surface_scale,
                max(-8, min(8, innovation)) if innovation is not None else 0,
                ((index - previous_pilot) * DT) if previous_pilot is not None else 0,
                innovation is not None,
            ))
        targets = (None, None)
        if index + delay < len(samples):
            true_snr = snrs(samples[index + delay].truth, probe)
            targets = tuple(math.log(actual / estimate) if actual > 0 and estimate > 0 else None
                            for actual, estimate in zip(true_snr, snrs(nominal, probe)))
        models.append(Estimate(nominal, tuple(inputs), targets))
    return models


def features_for(features, method):
    if method == "physical_no_pilot":
        return replace(features, pilot_log_ratio=0.0, pilot_valid=False, pilot_age_s=0.0)
    return features


def fitted(train_rows):
    models = {}
    for method in METHODS[1:]:
        fit_method = "physical" if method == "physical_no_pilot" else method
        rows = [
            (features_for(feature, method), target)
            for estimates in train_rows for est in estimates
            for feature, target in zip(est.inputs, est.targets) if target is not None
        ]
        inputs, targets = zip(*rows)
        models[method] = LinkMarginEstimator(fit_method, alpha=0.08, hidden_units=24,
                                              seed=509).fit(inputs, targets)
    return models


def estimates_for(estimate, model, method, margin):
    links = []
    for side, features in zip(BRANCHES, estimate.inputs):
        nominal = getattr(estimate.nominal, side)
        correction = model.predict(features_for(features, method), conservative=False) if model else 0.0
        links.append(replace(nominal, a=nominal.a * math.exp(max(-8, min(8, margin + correction)))))
    return optics.LinkPair(*links)


def choose(pair, config, cap, *, passive=False):
    action = optics.optimize(pair, config, passive=passive)
    if action is not None and optics.action_cost(action, config) > cap:
        return None
    return action


def score(episode, estimates, model, method, margin, delay, cadence, config, cap, oracle_actions):
    samples = episode.samples
    actions, mins = [], []
    predictions = []
    for i, sample in enumerate(samples):
        if method == "oracle":
            prediction, action = sample.truth, oracle_actions[i]
        elif i >= delay:
            prediction = estimates_for(estimates[i - delay], model, method, margin)
            action = choose(prediction, config, cap)
        else:
            prediction, action = sample.truth, None
        if action is not None:
            assert action.m_r + action.m_t <= config.max_elements
            assert max(action.beta_r, action.beta_t) <= config.max_gain
        actions.append(action)
        predictions.append(prediction)
        mins.append(snrs(sample.truth, action))

    messages = []
    eligible = [i for i in range(WARMUP, len(samples) - 1) if samples[i].eligibility]
    outage_states = {i: not (samples[i].truth.r.available and samples[i].truth.t.available)
                     for i in eligible}
    costs = [optics.action_cost(actions[i], config) if actions[i] else 0.0 for i in eligible]
    under_threshold, coverage_trials, action_errors = 0, 0, []
    for i in eligible:
        if actions[i] and method != "oracle":
            for actual, estimate in zip(mins[i], snrs(predictions[i], actions[i])):
                coverage_trials += 1
                under_threshold += actual < estimate - 1e-10
                if actual > 0 and estimate > 0:
                    action_errors.append(abs(math.log(actual / estimate)) / LOG10)
    for i in eligible:
        if (i - WARMUP) % 2:
            continue
        # Two scheduled blind transmissions. The same packet is decoded by
        # both branches. Each receiver can succeed on a different attempt.
        # At another release two ticks later there is no overlap.
        attempt_indices = [j for j in (i, i + 1)
                           if (j - i) * DT + AIRTIME +
                           (PILOT_AIRTIME if j % cadence == 0 else 0.0) <= DEADLINE]
        per_branch_failures = [1.0, 1.0]
        delivered = [False, False]
        for j in attempt_indices:
            for side, sinr in enumerate(mins[j]):
                chance = receive_probability(sinr) if actions[j] else 0.0
                per_branch_failures[side] *= 1 - chance
                delivered[side] |= samples[j].uniforms[side] < chance
        expected = [1 - failure for failure in per_branch_failures]
        messages.append(dict(
            layout=episode.layout, seed=episode.seed, scenario=episode.scenario,
            method=method, release_s=samples[i].time,
            r_on_time=int(delivered[0]), t_on_time=int(delivered[1]),
            joint_on_time=int(all(delivered)), joint_expected=math.prod(expected),
            r_expected=expected[0], t_expected=expected[1], opportunities=len(attempt_indices),
            release_path_blocked=int(outage_states[i]),
            release_oracle_feasible=int(oracle_actions[i] is not None),
            release_configured=int(actions[i] is not None),
        ))
    counts = dict(
        layout=episode.layout, seed=episode.seed, scenario=episode.scenario, method=method,
        steps=len(eligible), blocked=sum(outage_states.values()),
        oracle_feasible=sum(oracle_actions[i] is not None for i in eligible),
        panel_cost=sum(costs), scheduled_pilots=sum(i % cadence == 0 for i in range(len(samples))),
        data_settings=sum(actions[i] is not None for i in eligible),
        coverage_trials=coverage_trials, below_estimate=under_threshold,
        action_positive_abs_error_db=sum(action_errors), action_positive_links=len(action_errors),
    )
    return messages, counts


def group_report(messages, counts):
    total, n = sum(r["joint_expected"] for r in messages), len(messages)
    return {
        "packets": n, "joint_expected": total / n, "joint_on_time": sum(r["joint_on_time"] for r in messages) / n,
        "reflection_expected": sum(r["r_expected"] for r in messages) / n,
        "transmission_expected": sum(r["t_expected"] for r in messages) / n,
        "steps": sum(r["steps"] for r in counts), "blocked": sum(r["blocked"] for r in counts),
        "oracle_feasible": sum(r["oracle_feasible"] for r in counts),
        "mean_panel_cost": sum(r["panel_cost"] for r in counts) / max(1, sum(r["steps"] for r in counts)),
        "scheduled_pilots": sum(r["scheduled_pilots"] for r in counts),
        "data_settings": sum(r["data_settings"] for r in counts),
        "estimated_snr_not_overstated_fraction": 1 - sum(r["below_estimate"] for r in counts) /
        sum(r["coverage_trials"] for r in counts) if sum(r["coverage_trials"] for r in counts) else None,
        "mean_abs_effective_snr_error_db": sum(r["action_positive_abs_error_db"] for r in counts) /
        sum(r["action_positive_links"] for r in counts) if sum(r["action_positive_links"] for r in counts) else None,
    }


def paired_interval(packets, left, right, stochastic=False):
    clusters = defaultdict(lambda: defaultdict(lambda: [0.0, 0.0]))
    value_key = "joint_on_time" if stochastic else "joint_expected"
    for row in packets:
        if row["method"] in (left, right):
            item = clusters[row["layout"]][row["seed"]]
            item[0] += row[value_key] * (1 if row["method"] == left else -1)
            item[1] += 0.5
    full = [item for site in clusters.values() for item in site.values()]
    rng = seeded("bootstrap", left, right)
    draws = []
    for _ in range(4000):
        picks = [item for site in clusters.values()
                 for item in rng.choices(list(site.values()), k=len(site))]
        draws.append(sum(x for x, _ in picks) / sum(n for _, n in picks))
    draws.sort()
    return dict(delta=sum(x for x, _ in full) / sum(n for _, n in full),
                lower=draws[99], upper=draws[3899], clusters=len(full))
