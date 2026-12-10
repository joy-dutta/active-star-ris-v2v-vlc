"""Radiometric, per-tile rays for the NLoS STAR-RIS evidence study.

The measured low-beam table supplies angular shape. Absolute modulated
headlamp intensity and active-tile parameters are explicit design inputs.
This model uses deterministic geometric rays with blocker and aperture tests.
It conditions on a specified steerable output lobe and omits multipath.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from . import optics, paper_dimensioning as paper
from .optical_measurements import LampTable


RECONSTRUCTION = paper.Reconstruction()
RESPONSIVITY = (RECONSTRUCTION.responsivity_a_per_w * RECONSTRUCTION.pd_gain
                * RECONSTRUCTION.filter_gain * RECONSTRUCTION.concentrator_gain)
RX_RMS_W = math.sqrt(RECONSTRUCTION.receiver_noise) / RESPONSIVITY
TX_AXIS_W_SR = (RECONSTRUCTION.eta_w_per_a *
                math.sqrt(paper.dbm_watts(RECONSTRUCTION.tx_dbm) / RECONSTRUCTION.tx_reference_ohm) *
                2 / (math.pi * RECONSTRUCTION.divergence_rad**2))
PANEL_AREA_M2 = math.pi * (RECONSTRUCTION.aperture_element_m / 2)**2
PD_AREA_M2 = math.pi * (RECONSTRUCTION.aperture_pd_m / 2)**2


def miss_box(point, endpoints, low, high):
    """Vectorized open-segment slab test, with one shared ray endpoint."""
    delta = endpoints - point
    parallel = np.abs(delta) < 1e-12
    outside = parallel & ((point < low) | (point > high))
    safe = np.where(parallel, 1., delta)
    start, end = (low - point) / safe, (high - point) / safe
    first = np.max(np.where(parallel, -np.inf, np.minimum(start, end)), axis=1)
    last = np.min(np.where(parallel, np.inf, np.maximum(start, end)), axis=1)
    intersects = ((np.maximum(first, 1e-8) <= np.minimum(last, 1. - 1e-8))
                  & ~np.any(outside, axis=1))
    return ~intersects


def clear(point, tiles, buildings, vehicles):
    result = np.ones(len(tiles), dtype=bool)
    for b in buildings:
        result &= miss_box(point, tiles, (b.xmin, b.ymin, 0.), (b.xmax, b.ymax, b.height))
    for car in vehicles:
        fx, fy = car.forward
        basis = np.array(((fx, -fy, 0.), (fy, fx, 0.), (0., 0., 1.)))
        origin = (car.x, car.y, 0.)
        width = car.width / 2
        result &= miss_box((point - origin) @ basis, (tiles - origin) @ basis,
                           (-car.length, -width, 0.), (0., width, car.height))
    return result


@dataclass(frozen=True)
class OutputBeam:
    half_power_deg: float = 5.0
    aim_error_deg: float = 0.0
    steering_limit_deg: float = 75.0
    extinction_per_m: float = 0.0

    @property
    def order(self):
        return -math.log(2) / math.log(math.cos(math.radians(self.half_power_deg)))

    @property
    def density_at_pd(self):
        m = self.order
        return (m + 1) / (2 * math.pi) * math.cos(math.radians(self.aim_error_deg))**m


@dataclass(frozen=True)
class Branch:
    signal: np.ndarray   # Accumulated aperture-transfer term per W/sr launch intensity.
    noise2: np.ndarray   # Accumulated squared outgoing power transfers.
    noise1: np.ndarray   # Accumulated outgoing transfers for correlated-noise sensitivity.

    @classmethod
    def from_rays(cls, incident, outgoing):
        return cls(np.cumsum(incident * outgoing), np.cumsum(outgoing**2), np.cumsum(outgoing))

    def noise_factor(self, correlation):
        return (1. - correlation) * self.noise2 + correlation * self.noise1**2


@dataclass(frozen=True)
class Geometry:
    tx: optics.VehiclePose
    reflection: optics.VehiclePose
    transmission: optics.VehiclePose
    scene: optics.Scene
    vehicles: tuple[optics.VehiclePose, ...]

    @property
    def targets(self):
        return self.reflection, self.transmission


class RayModel:
    def __init__(self, table: LampTable, budget: int):
        self.table = table
        self.budget = budget
        self.config = paper.cfg(RECONSTRUCTION, budget, 2.)
        self.offsets = np.asarray(paper.panel_offsets(budget, RECONSTRUCTION.pitch_m))

    def paths(self, geometry, beam, family='measured_grid', percentile=50, centre=False):
        inputs, outputs, supported, outside = self.paths_for_profiles(geometry, beam, (percentile,), family, centre)
        return inputs[0], outputs, supported, outside

    def paths_for_profiles(self, geometry, beam, percentiles, family='measured_grid', centre=False):
        """Share geometric ray tests across irradiance profiles on the same grid."""
        nx, ny = geometry.scene.normal
        normal = np.array((nx, ny, 0.))
        centre_xyz = np.asarray(geometry.scene.panel_xyz)
        tiles = centre_xyz[None, :] if centre else (centre_xyz +
                self.offsets @ np.array(((-ny, nx, 0.), (0., 0., 1.))))
        tx, buildings = geometry.tx, geometry.scene.buildings
        incident = np.zeros((len(percentiles), len(tiles)))
        outside = np.zeros(len(tiles), dtype=bool)
        usable = np.zeros(len(tiles), dtype=bool)
        occluders = tuple(v for v in geometry.vehicles if v.vehicle_id != tx.vehicle_id)
        fx, fy = tx.forward
        for origin in optics._headlamps(tx, self.config):
            lamp = np.asarray(origin)
            displacement = tiles - lamp
            ranges = np.linalg.norm(displacement, axis=1)
            heading = displacement @ (fx, fy, 0.)
            lateral = displacement @ (fy, -fx, 0.)
            azimuth = np.degrees(np.arctan2(lateral, heading))
            elevation = np.degrees(np.arctan2(displacement[:, 2], np.hypot(lateral, heading)))
            illuminated = (np.abs(displacement @ normal) / ranges
                           >= math.cos(math.radians(beam.steering_limit_deg)))
            candidates = illuminated & clear(lamp, tiles, buildings, occluders)
            shape = np.stack([self.table.evaluate(azimuth, elevation, family, q) for q in percentiles])
            in_table = np.all(np.isfinite(shape), axis=0)
            outside |= candidates & ~in_table
            usable |= candidates & in_table
            projected_area = PANEL_AREA_M2 * np.abs(displacement @ normal) / ranges
            incident += np.where(candidates & in_table, shape, 0.) * projected_area / ranges**2 * np.exp(
                -beam.extinction_per_m * ranges)

        outgoing_rays = []
        tx_side = (np.array((tx.x, tx.y, self.config.headlamp_height_m)) - centre_xyz) @ normal
        minimum_rx_cosine = math.cos(math.radians(self.config.receiver_half_angle_deg))
        for branch, car in enumerate(geometry.targets):
            receiver = np.asarray(optics._receiver(car, self.config))
            delta = tiles - receiver
            ranges = np.linalg.norm(delta, axis=1)
            rx_cosine = delta @ (*car.forward, 0.) / ranges
            side = tx_side * ((receiver - centre_xyz) @ normal)
            qualifies = side > 0 if branch == 0 else side < 0
            in_steering = (np.abs(delta @ normal) / ranges
                          >= math.cos(math.radians(beam.steering_limit_deg)))
            occluders = tuple(v for v in geometry.vehicles if v.vehicle_id != car.vehicle_id)
            accepted = qualifies & in_steering & (rx_cosine >= minimum_rx_cosine) & clear(
                receiver, tiles, buildings, occluders)
            receive_solid_angle = PD_AREA_M2 * np.maximum(0., rx_cosine) / ranges**2
            outgoing = np.where(accepted, np.minimum(1., beam.density_at_pd * receive_solid_angle)
                                * np.exp(-beam.extinction_per_m * ranges), 0.)
            outgoing_rays.append(outgoing)
        return incident, outgoing_rays, bool(np.any(usable)), bool(np.any(outside))

    def prefix(self, geometry, beam, family='measured_grid', percentile=50):
        inputs, outputs, support, outside = self.paths(geometry, beam, family, percentile)
        result = tuple(Branch.from_rays(inputs[k::2], outputs[k][k::2]) for k in (0, 1))
        return result, support, outside

    def centre(self, geometry, beam, launch, noise_rms_w, family):
        inputs, outputs, _, _ = self.paths(geometry, beam, family, centre=True)
        return optics.LinkPair(*(optics.Link((launch * inputs[0] * out[0])**2, (noise_rms_w * out[0])**2,
                                             RX_RMS_W**2) for out in outputs))


def target_snr(target_mbps, config, margin_db=0.):
    return optics.required_snr(target_mbps, config) * 10**(margin_db / 10)


def launch_at_threshold(branch, gain, target, noise_rms_w, correlation=0.):
    """Required on-axis modulated radiant intensity of *each* headlamp, W/sr."""
    noise = RX_RMS_W**2 / gain**2 + noise_rms_w**2 * branch.noise_factor(correlation)
    rhs = np.sqrt(target * noise)
    return np.divide(rhs, branch.signal, out=np.full_like(rhs, np.inf), where=branch.signal > 0.)


def joint_launch(prefixes, gain, target, noise_rms_w, correlation=0.):
    return max(float(np.min(launch_at_threshold(b, gain, target, noise_rms_w, correlation))) for b in prefixes)


def joint_noise_limit(prefixes, gain, target, launch, correlation=0.):
    """Largest input-referred per-element RMS noise that permits both targets."""
    limits = []
    for branch in prefixes:
        numerator = (launch * branch.signal)**2 / target - (RX_RMS_W / gain)**2
        denominator = branch.noise_factor(correlation)
        allowed = np.divide(numerator, denominator, out=np.zeros_like(numerator), where=denominator > 0.)
        limits.append(math.sqrt(max(0., float(np.max(allowed)))))
    return min(limits)


def best_config(options, config, passive=False):
    """Exact cost minimization on two disjoint lists, each at most half the budget."""
    if any(not x for x in options):
        return None
    choices = []
    for side in options:
        choices.append(min(side, key=lambda x: (config.count_weight * x[0] / config.max_elements
                                               + (1. - config.count_weight) * (x[1] - 1) / (config.max_gain - 1),
                                               x[0], x[1])))
    (m_r, beta_r), (m_t, beta_t) = choices
    return optics.Action(m_r, m_t, beta_r, beta_t, passive=passive)


def explicit_action(prefixes, config, threshold, launch, noise_rms_w, gains, correlation=0., passive=False):
    options = []
    for branch in prefixes:
        side = []
        for gain in gains:
            ms = np.flatnonzero(launch_at_threshold(branch, gain, threshold, noise_rms_w, correlation) <= launch)
            if ms.size:
                side.append((int(ms[0]) + 1, gain))
        options.append(side)
    return best_config(options, config, passive)



def snr_pair(prefixes, action, launch, noise_rms_w, correlation=0.):
    if action is None:
        return 0., 0.
    output = []
    for branch, count, gain in zip(prefixes, (action.m_r, action.m_t), (action.beta_r, action.beta_t), strict=True):
        i = count - 1
        extra = 0. if action.passive else (noise_rms_w * gain)**2 * branch.noise_factor(correlation)[i]
        output.append(float((launch * gain * branch.signal[i])**2 / (RX_RMS_W**2 + extra)))
    return tuple(output)
