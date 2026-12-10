"""Evaluate the analytical count and shared-aperture design equations."""

from __future__ import annotations

import csv
from dataclasses import dataclass, replace
import math

from . import optics


TARGETS = (2.0, 4.0, 6.0, 8.0)
DISTANCES = (10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0)
BUDGETS = (64, 256, 1024, 4096)
PASSIVE_GAIN = 1.0
PRIMARY_GAIN = 10


def dbm_watts(dbm: float) -> float:
    return 10.0 ** ((dbm - 30.0) / 10.0)


@dataclass(frozen=True)
class Reconstruction:
    """Table I anchors with explicit assumptions for omitted parameters.

    All noise coefficients are referred to an equivalent receiver current.
    Electrical signal power is referenced to a defined transmitter impedance
    before applying eta in W/A. These impedances are study assumptions.
    """

    bandwidth_hz: float = 5e6
    tx_dbm: float = 15
    tx_reference_ohm: float = 50
    noise_reference_ohm: float = 50
    active_noise_dbm: float = -80
    receiver_load_ohm: float = 50
    temperature_k: float = 300
    noise_factor: float = 1
    aperture_element_m: float = .01
    aperture_pd_m: float = .01
    divergence_rad: float = .16
    rho: float = .0175
    extinction_per_m: float = 0
    eta_w_per_a: float = .44
    responsivity_a_per_w: float = .54
    pd_gain: float = 50
    filter_gain: float = 1
    concentrator_gain: float = 1
    background_a: float = 740e-6
    lamp_spacing_m: float = 1.2
    lamp_height_m: float = .65
    pd_height_m: float = .75
    pd_half_fov_deg: float = 85.0
    pitch_m: float = .011

    @property
    def electrical_scale(self) -> float:
        transceiver = (self.eta_w_per_a * self.responsivity_a_per_w * self.pd_gain
                       * self.filter_gain * self.concentrator_gain)
        return transceiver**2 * dbm_watts(self.tx_dbm) / self.tx_reference_ohm

    @property
    def receiver_noise(self) -> float:
        thermal = 4 * 1.380649e-23 * self.temperature_k * self.bandwidth_hz / self.receiver_load_ohm
        shot = 2 * 1.602176634e-19 * self.pd_gain * self.bandwidth_hz * self.background_a
        return self.noise_factor * (thermal + shot)

    @property
    def active_noise(self) -> float:
        return dbm_watts(self.active_noise_dbm) / self.noise_reference_ohm


def hop(longitudinal, lateral, height, aperture, p: Reconstruction, rotation_rad=0.0):
    """Implement the supplied draft's Eq. (9)/(10) as written for clear paths."""
    if longitudinal <= 0:
        return 0.0
    z = abs(height)
    length = math.hypot(longitudinal, lateral, z)
    slope = (1 + abs(rotation_rad)) / p.rho
    return (.5 * (aperture / p.divergence_rad / length)**2
            * (longitudinal / length)**slope
            * math.exp(-z / (2 * p.rho * length) - p.extinction_per_m * length))


def coefficients(incoming, outgoing, p):
    return optics.Link(p.electrical_scale * (incoming * outgoing)**2,
                       p.active_noise * outgoing**2, p.receiver_noise)


def sizing(link, beta, threshold, active=True):
    """Paper's minimum-count root without truncation at the panel budget."""
    if link.a <= 0:
        return None
    a = link.a * beta**2
    b = threshold * link.b * beta**2 if active else 0.0
    half = b / (2 * a)
    root = half + math.hypot(half, math.sqrt(threshold * link.d / a))
    return max(1, math.ceil(root))


def direct_integer_search(link, beta, target, config, limit, active=True):
    """Numerically evaluate capacity and find the first integer that meets it."""
    def meets(count):
        return optics.rate_mbps(link, count, beta, config, passive=not active) >= target
    if not meets(limit):
        return None
    lo, hi = 0, limit
    while hi - lo > 1:
        middle = (lo + hi) // 2
        if meets(middle):
            hi = middle
        else:
            lo = middle
    return hi


def cfg(p, budget, rate_r, rate_t=None, weight=.7):
    return replace(optics.DEFAULT_CONFIG, max_elements=budget,
                   bandwidth_mhz=p.bandwidth_hz / 1e6, max_gain=PRIMARY_GAIN,
                   count_weight=weight, target_r_mbps=rate_r,
                   target_t_mbps=rate_r if rate_t is None else rate_t,
                   lamp_spacing_m=p.lamp_spacing_m, headlamp_height_m=p.lamp_height_m,
                   receiver_height_m=p.pd_height_m, receiver_half_angle_deg=p.pd_half_fov_deg)


def fixed_gain(pair, config, gain):
    r = optics.required_elements(pair.r, gain, config.target_r_mbps, config)
    t = optics.required_elements(pair.t, gain, config.target_t_mbps, config)
    if r is None or t is None or r + t > config.max_elements:
        return None
    return optics.Action(r, t, gain, gain)


def aligned_link(distance, p, source_height_offset=.10, receiver_height_offset=0.0,
                 source_lateral=0.0, z_shift=0.0, u_shift=0.0, side=1):
    # Tile plane spans cross-range and height. The aligned rays approach from
    # opposite sides for T and from the same half-space for R.
    lamps = sum(hop(10.0, source_lateral + u_shift + sign * p.lamp_spacing_m / 2,
                   source_height_offset + z_shift, p.aperture_element_m, p)
                for sign in (-1, 1))
    outgoing = hop(distance, side * u_shift, receiver_height_offset + z_shift, p.aperture_pd_m, p)
    return lamps, outgoing


def panel_offsets(count, pitch):
    width = math.ceil(math.sqrt(count))
    scale = (width - 1) / 2
    grid = [((i - scale) * pitch, (j - scale) * pitch)
            for i in range(width) for j in range(width)]
    return sorted(grid, key=lambda xy: (math.hypot(*xy), xy))[:count]


def explicit_rate(hops, gain, p, config, passive=False):
    """Element-wise optical sum and independent noise sum, Eq. (20)."""
    signal = math.fsum(inc * out for inc, out in hops)
    amplifier = (0.0 if passive else gain**2 * p.active_noise
                 * math.fsum(out**2 for _, out in hops))
    snr = p.electrical_scale * (gain * signal)**2 / (amplifier + p.receiver_noise)
    return config.bandwidth_mhz * math.log1p(optics.IMDD_SCALE * snr) / (2 * math.log(2))


def split_panel(offsets, m_r, m_t):
    # Assign from one centre-out ordering, interleaving whenever possible.
    # This constructs one explicit feasible disjoint mode partition.
    reflection, transmission = [], []
    for index in range(m_r + m_t):
        if len(reflection) < m_r and (index % 2 == 0 or len(transmission) == m_t):
            reflection.append(offsets[index])
        else:
            transmission.append(offsets[index])
    assert len(reflection) == m_r and len(transmission) == m_t
    return reflection, transmission


def static_experiment(p):
    counts, choices, element_checks = [], [], []
    for phi in (.12, .16, .20):
        condition = replace(p, divergence_rad=phi)
        for d in DISTANCES:
            for rate in TARGETS:
                conf = cfg(condition, 4096, rate)
                link = coefficients(*aligned_link(d, condition), condition)
                target_snr = optics.required_snr(rate, conf)
                for mode, gain in (("passive", 1), ("active", 1), ("active", 2),
                                   ("active", 4), ("active", 8), ("active", 10)):
                    active = mode == "active"
                    count = sizing(link, gain, target_snr, active)
                    direct = direct_integer_search(link, gain, rate, conf, max(4096, count * 2), active)
                    assert count == direct, (count, direct)
                    counts.append(dict(divergence_rad=phi, receiver_distance_m=d,
                                       target_mbps=rate, target_snr_db=10 * math.log10(target_snr),
                                       mode=mode, gain=gain, closed_form_count=count,
                                       numerical_count=direct, within_4096=count <= 4096))
    for budget in BUDGETS:
        for r_dist in DISTANCES:
            for t_dist in DISTANCES:
                pair = optics.LinkPair(*(coefficients(*aligned_link(d, p), p) for d in (r_dist, t_dist)))
                for r_rate, t_rate in ((2., 2.), (4., 4.), (6., 6.), (8., 8.), (2., 4.), (4., 2.)):
                    conf = cfg(p, budget, r_rate, t_rate)
                    policies = {
                        "unity_passive": optics.optimize(pair, conf, passive=True),
                        **{f"fixed_active_{g}": fixed_gain(pair, conf, g) for g in (1, 2, 4, 8, 10)},
                        "joint_active_optimum": optics.optimize(pair, conf),
                    }
                    # Cost optimality uses the same capacity constraint and
                    # same actuation variables for all feasible active policies.
                    joint = policies["joint_active_optimum"]
                    for method, action in policies.items():
                        if action:
                            assert all(optics.meets_target(pair, action, conf))
                            if not action.passive:
                                assert joint is not None
                                assert optics.action_cost(joint, conf) <= optics.action_cost(action, conf) + 1e-12
                        choices.append(dict(
                            budget=budget, r_distance_m=r_dist, t_distance_m=t_dist,
                            r_target_mbps=r_rate, t_target_mbps=t_rate, controller=method,
                            feasible=action is not None, count_r=action.m_r if action else "",
                            count_t=action.m_t if action else "", gain_r=action.beta_r if action else "",
                            gain_t=action.beta_t if action else "",
                            cost=optics.action_cost(action, conf) if action else "",
                        ))
                    if joint is not None and budget == 1024:
                        allocation = split_panel(panel_offsets(budget, p.pitch_m), joint.m_r, joint.m_t)
                        explicit = [explicit_rate(
                            [aligned_link(distance, p, z_shift=v, u_shift=u, side=side)
                             for u, v in tiles], gain, p, conf)
                            for distance, tiles, side, gain in zip(
                                (r_dist, t_dist), allocation, (-1, 1), (joint.beta_r, joint.beta_t))]
                        uniform = optics.action_rates(pair, joint, conf)
                        element_checks.append(dict(
                            r_distance_m=r_dist, t_distance_m=t_dist, r_target_mbps=r_rate,
                            t_target_mbps=t_rate, gain_r=joint.beta_r, gain_t=joint.beta_t,
                            m_r=joint.m_r, m_t=joint.m_t, uniform_r=uniform[0], uniform_t=uniform[1],
                            elementwise_r=explicit[0], elementwise_t=explicit[1],
                            elementwise_pass=explicit[0] >= r_rate and explicit[1] >= t_rate,
                        ))
    return counts, choices, element_checks


def write(path, table):
    with path.open("w", newline="", encoding="utf-8") as handle:
        out = csv.DictWriter(handle, fieldnames=list(table[0]))
        out.writeheader()
        out.writerows(table)
