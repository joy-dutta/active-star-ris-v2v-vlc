"""Independent synthetic optical reference and observable probe.

The controller's coarse cosine channel and this reference share exact ray
intersection geometry and the uniform-element SNR equation. The reference
uses separate horizontal and vertical headlamp profiles, a detector acceptance
curve, surface vignetting, and an explicit background-noise term. Values are
dimensionless normalized coefficients, not calibrated hardware data.
"""

from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
from math import atan2, cos, degrees, exp, hypot, isfinite, log10, radians
from random import Random
from typing import Iterable

from sumo_poc.optics import (
    Action, Conditions, DEFAULT_CONFIG, Link, LinkPair, OpticsConfig, Point3,
    Scene, VehiclePose, _clear, snr,
)


# Hand-specified normalized radiometry samples from broad automotive-style
# lobes. These are example curves, not scans from a manufacturer's device.
HORIZONTAL = ((0, 1.00), (12, 0.99), (25, 0.83), (40, 0.58),
              (55, 0.30), (72, 0.09), (88, 0.00))
VERTICAL = ((0, 1.00), (3, 0.99), (8, 0.73), (15, 0.36),
            (26, 0.10), (45, 0.00))


@dataclass(frozen=True)
class DeviceProfile:
    """Latent per-session optical variation, excluded from controller inputs."""

    lamp_yaw_offset_deg: float
    lamp_pitch_offset_deg: float
    lamp_vertical_width: float
    lamp_left_fraction: float
    lamp_strength: float
    detector_horizontal_deg: float
    detector_vertical_deg: float
    reflection_throughput: float
    transmission_throughput: float
    absorption_shape: float
    amplifier_noise_factor: float
    dark_noise_factor: float
    ambient_heading_deg: float
    ambient_noise_factor: float


def make_profile(site: str, seed: int) -> DeviceProfile:
    """Generate a reproducible, hidden variant for each site and episode."""
    material = sha256(f"optical-profile-v1:{site}:{seed}".encode("utf-8")).digest()
    rng = Random(int.from_bytes(material[:8], "big"))
    return DeviceProfile(
        lamp_yaw_offset_deg=rng.uniform(-8.0, 8.0),
        lamp_pitch_offset_deg=rng.uniform(-1.0, 2.0),
        lamp_vertical_width=rng.uniform(0.91, 1.28),
        lamp_left_fraction=rng.uniform(0.42, 0.58),
        lamp_strength=rng.uniform(0.91, 1.20),
        detector_horizontal_deg=rng.uniform(68.0, 84.0),
        detector_vertical_deg=rng.uniform(29.0, 42.0),
        reflection_throughput=rng.uniform(0.83, 0.99),
        transmission_throughput=rng.uniform(0.80, 0.97),
        absorption_shape=rng.uniform(0.23, 0.57),
        amplifier_noise_factor=rng.uniform(0.71, 1.45),
        dark_noise_factor=rng.uniform(0.71, 0.98),
        ambient_heading_deg=rng.uniform(0.0, 360.0),
        ambient_noise_factor=rng.uniform(0.31, 0.70),
    )


def _sample_curve(samples: tuple[tuple[int, float], ...], angle_deg: float) -> float:
    angle = abs(angle_deg)
    for (x0, y0), (x1, y1) in zip(samples, samples[1:]):
        if angle <= x1:
            return y0 + (y1 - y0) * (angle - x0) / (x1 - x0)
    return 0.0


def _angles(point: Point3, target: Point3, vehicle: VehiclePose) -> tuple[float, float, float]:
    dx, dy, dz = (b - a for a, b in zip(point, target))
    fx, fy = vehicle.forward
    yaw = degrees(atan2(dy * fx - dx * fy, dx * fx + dy * fy))
    elevation = degrees(atan2(dz, hypot(dx, dy)))
    return yaw, elevation, hypot(dx, dy, dz)


def _panel_projection(point: Point3, scene: Scene) -> tuple[float, float]:
    dx, dy, dz = (a - b for a, b in zip(point, scene.panel_xyz))
    nx, ny = scene.normal
    signed = dx * nx + dy * ny
    return signed, min(1.0, abs(signed) / max(1e-12, hypot(dx, dy, dz)))


def _spread(distance: float, extinction: float, config: OpticsConfig) -> float:
    return (config.reference_distance_m / max(distance, 1.0))**2 * exp(-extinction * distance)


def _detector_acceptance(yaw: float, elevation: float, profile: DeviceProfile) -> float:
    # Elliptical acceptance and appreciable roll-off near the aperture edge.
    off_axis = hypot(yaw / profile.detector_horizontal_deg, elevation / profile.detector_vertical_deg)
    if off_axis >= 1:
        return 0.0
    projection = max(0.0, cos(radians(yaw)) * cos(radians(elevation)))
    return projection**0.7 * (1.0 - off_axis**4)**1.35


def _receiver_noise(rx: VehiclePose, ambient: float,
                    profile: DeviceProfile, config: OpticsConfig) -> float:
    incidence = max(0.0, cos(radians(rx.heading_deg - profile.ambient_heading_deg)))
    # The dark/thermal floor is independent of background. A separate shot
    # noise proxy grows linearly with background optical intensity.
    background_noise = profile.ambient_noise_factor * ambient * (0.51 + 0.90 * incidence**2)
    return config.receiver_floor * (profile.dark_noise_factor + background_noise)


def _reference_link(
    tx: VehiclePose, rx: VehiclePose, occupants: tuple[VehiclePose, ...],
    scene: Scene, conditions: Conditions, profile: DeviceProfile,
    reflection: bool, config: OpticsConfig,
) -> Link:
    receiver = (rx.x, rx.y, config.receiver_height_m)
    panel = scene.panel_xyz
    vehicles = tuple(v for v in occupants if v.vehicle_id not in (tx.vehicle_id, rx.vehicle_id))
    receiver_noise = _receiver_noise(rx, conditions.ambient, profile, config)
    unavailable = Link(0.0, 0.0, receiver_noise)
    receiver_side, exit_cos = _panel_projection(receiver, scene)
    if abs(receiver_side) < 1e-9 or not _clear(panel, receiver, scene.buildings, vehicles):
        return unavailable

    yaw, elevation, distance = _angles(receiver, panel, rx)
    acceptance = _detector_acceptance(yaw, elevation, profile)
    if acceptance == 0.0:
        return unavailable

    # Directional transmission and reflection have different angular roll-off.
    # The exponent approximates aperture projection with fixed vignetting.
    exit_curve = (0.74 + 0.26 * exit_cos) * exit_cos**0.43
    exit_gain = _spread(distance, conditions.extinction, config) * acceptance * exit_curve
    fx, fy = tx.forward
    half_spacing = config.lamp_spacing_m / 2.0
    collected = 0.0
    for index, offset in enumerate((-half_spacing, half_spacing)):
        lamp = (tx.x - offset * fy, tx.y + offset * fx, config.headlamp_height_m)
        source_side, incidence = _panel_projection(lamp, scene)
        if abs(source_side) < 1e-9 or (source_side * receiver_side > 0) != reflection:
            continue
        if not _clear(lamp, panel, scene.buildings, vehicles):
            continue
        yaw, elevation, distance = _angles(lamp, panel, tx)
        yaw -= profile.lamp_yaw_offset_deg + (-2.0 if index == 0 else 2.0)
        elevation = (elevation - profile.lamp_pitch_offset_deg) / profile.lamp_vertical_width
        beam = _sample_curve(HORIZONTAL, yaw) * _sample_curve(VERTICAL, elevation)
        weight = profile.lamp_left_fraction if index == 0 else 1.0 - profile.lamp_left_fraction
        entry_gain = _spread(distance, conditions.extinction, config) * incidence**0.34
        collected += weight * beam * entry_gain
    if collected == 0.0:
        return unavailable

    relative_throughput = (
        profile.reflection_throughput if reflection else profile.transmission_throughput
    )
    contamination = max(0.0, 1.0 - conditions.surface_scale)
    surface_loss = exp(-contamination * (0.80 + profile.absorption_shape / (0.35 + exit_cos)))
    throughput = relative_throughput * surface_loss
    signal_intensity = (
        collected * profile.lamp_strength * conditions.lamp_scale * throughput * exit_gain
    )
    # Amplifier noise emerges at the surface, so it goes through the exit hop
    # and detector directly. It does not traverse the incoming lamp path.
    return Link(
        a=config.reference_snr_a * signal_intensity**2,
        b=config.reference_amp_b * profile.amplifier_noise_factor * exit_gain**2,
        d=receiver_noise,
    )


def reference_pair(
    tx: VehiclePose, rx_r: VehiclePose, rx_t: VehiclePose,
    blockers: Iterable[VehiclePose], scene: Scene, conditions: Conditions, profile: DeviceProfile,
    config: OpticsConfig = DEFAULT_CONFIG,
) -> LinkPair:
    """Reference available only to the evaluator and simulated probe sensor."""
    occupants = tuple(blockers)
    return LinkPair(
        _reference_link(tx, rx_r, occupants, scene, conditions, profile, True, config),
        _reference_link(tx, rx_t, occupants, scene, conditions, profile, False, config),
    )


@dataclass(frozen=True)
class PilotReading:
    """Per-region noisy SNR in dB. None represents a censored measurement."""

    r_db: float | None
    t_db: float | None


def pilot_action(config: OpticsConfig = DEFAULT_CONFIG) -> Action:
    """Fixed known probe using the same two-side surface budget as the data."""
    per_side = min(16, config.max_elements // 2)
    if per_side == 0:
        raise ValueError("two-region probe requires at least two available elements")
    gain = min(3, config.max_gain)
    return Action(per_side, per_side, gain, gain)


def observe_pilot(
    pair: LinkPair, config: OpticsConfig = DEFAULT_CONFIG, noise_r_db: float = 0.0,
    noise_t_db: float = 0.0, floor_db: float = -35.0,
) -> PilotReading:
    """Provide one scalar SNR observation per branch of a fixed probe.

    All policies should draw from the same exogenous noise stream at each tick
    if they request a probe. A scalar SNR cannot identify a, b, and d separately.
    The scheduler accounts for the pilot's airtime in the main experiment.
    """
    if not all(isfinite(value) for value in (noise_r_db, noise_t_db, floor_db)):
        raise ValueError("pilot noise and censoring floor must be finite")
    action = pilot_action(config)
    readings = []
    for link, count, gain, noise in (
        (pair.r, action.m_r, action.beta_r, noise_r_db),
        (pair.t, action.m_t, action.beta_t, noise_t_db),
    ):
        observed_snr = snr(link, count, gain)
        if observed_snr == 0.0:
            readings.append(None)
            continue
        reading_db = 10.0 * log10(observed_snr) + noise
        readings.append(reading_db if reading_db >= floor_db else None)
    return PilotReading(*readings)
