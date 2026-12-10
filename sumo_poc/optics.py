"""Optical layer for the SUMO experiment.

The channel coefficients are a normalized synthetic link budget. It retains
the manuscript's uniform-element SNR, rate proxy and joint resource problem
without assuming a measured amplifier or automotive headlamp calibration.
SUMO supplies vehicle geometry. It does not supply optical ground truth.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable


Point3 = tuple[float, float, float]
IMDD_SCALE = math.e / (2.0 * math.pi)


@dataclass(frozen=True)
class VehiclePose:
    """Front bump position and compass heading, in metres and degrees."""

    vehicle_id: str
    x: float
    y: float
    heading_deg: float
    length: float = 4.6
    width: float = 1.85
    height: float = 1.55
    speed: float = 0.0

    @property
    def forward(self) -> tuple[float, float]:
        azimuth = math.radians(self.heading_deg)
        return math.sin(azimuth), math.cos(azimuth)


@dataclass(frozen=True)
class Prism:
    """Opaque, ground-level, axis-aligned building box."""

    xmin: float
    ymin: float
    xmax: float
    ymax: float
    height: float

    def __post_init__(self) -> None:
        if not (
            all(math.isfinite(x) for x in (self.xmin, self.ymin, self.xmax, self.ymax, self.height))
            and self.xmin < self.xmax
            and self.ymin < self.ymax
            and self.height > 0
        ):
            raise ValueError("invalid building bounds")


@dataclass(frozen=True)
class Scene:
    panel_xyz: Point3 = (0.0, 0.0, 3.2)
    normal_xy: tuple[float, float] = (1.0, 0.0)
    buildings: tuple[Prism, ...] = ()

    def __post_init__(self) -> None:
        if not (
            all(math.isfinite(x) for x in (*self.panel_xyz, *self.normal_xy))
            and self.panel_xyz[2] > 0
            and math.hypot(*self.normal_xy) > 0
        ):
            raise ValueError("invalid optical panel geometry")

    @property
    def normal(self) -> tuple[float, float]:
        length = math.hypot(*self.normal_xy)
        return self.normal_xy[0] / length, self.normal_xy[1] / length


@dataclass(frozen=True)
class Conditions:
    """Extinction in 1/m and observable dimensionless environment proxies."""

    extinction: float = 0.0
    ambient: float = 1.0
    lamp_scale: float = 1.0
    surface_scale: float = 1.0

    def __post_init__(self) -> None:
        if not (
            all(math.isfinite(x) for x in (self.extinction, self.ambient, self.lamp_scale, self.surface_scale))
            and self.extinction >= 0
            and self.ambient > 0
            and 0 < self.lamp_scale <= 1.5
            and 0 < self.surface_scale <= 1.5
        ):
            raise ValueError("invalid optical conditions")


@dataclass(frozen=True)
class OpticsConfig:
    bandwidth_mhz: float = 5.0
    target_r_mbps: float = 1.0
    target_t_mbps: float = 1.0
    max_elements: int = 64
    max_gain: int = 10
    count_weight: float = 0.7
    reference_distance_m: float = 25.0
    reference_snr_a: float = 0.005
    reference_amp_b: float = 0.001
    receiver_floor: float = 1.0
    headlamp_height_m: float = 0.65
    receiver_height_m: float = 0.75
    lamp_spacing_m: float = 1.2
    headlamp_half_angle_deg: float = 82.0
    receiver_half_angle_deg: float = 85.0

    def __post_init__(self) -> None:
        values = (
            self.bandwidth_mhz, self.target_r_mbps, self.target_t_mbps, self.count_weight,
            self.reference_distance_m, self.reference_snr_a, self.reference_amp_b,
            self.receiver_floor, self.headlamp_height_m, self.receiver_height_m,
            self.lamp_spacing_m, self.headlamp_half_angle_deg, self.receiver_half_angle_deg,
        )
        if not all(math.isfinite(x) for x in values):
            raise ValueError("optics parameters must be finite")
        if not (
            self.bandwidth_mhz > 0 and self.target_r_mbps >= 0 and self.target_t_mbps >= 0
            and type(self.max_elements) is int and self.max_elements > 0
            and type(self.max_gain) is int and self.max_gain >= 1
            and 0 <= self.count_weight <= 1 and self.reference_distance_m > 0
            and self.reference_snr_a > 0 and self.reference_amp_b >= 0
            and self.receiver_floor > 0 and self.headlamp_height_m > 0
            and self.receiver_height_m > 0 and self.lamp_spacing_m >= 0
            and 0 < self.headlamp_half_angle_deg <= 90
            and 0 < self.receiver_half_angle_deg <= 90
            and max(self.target_r_mbps, self.target_t_mbps) / self.bandwidth_mhz < 100
        ):
            raise ValueError("invalid optics configuration")


@dataclass(frozen=True)
class Link:
    """Uniform-element coefficients before multiplying by M or gain."""

    a: float
    b: float
    d: float

    def __post_init__(self) -> None:
        if not (
            all(math.isfinite(x) for x in (self.a, self.b, self.d))
            and self.a >= 0 and self.b >= 0 and self.d > 0
        ):
            raise ValueError("invalid link coefficients")

    @property
    def available(self) -> bool:
        return self.a > 0.0


@dataclass(frozen=True)
class LinkPair:
    r: Link
    t: Link


@dataclass(frozen=True)
class HopGeometry:
    tx_distance: float
    rx_distance: float
    tx_cos: float
    rx_cos: float
    panel_entry_cos: float
    panel_exit_cos: float


@dataclass(frozen=True)
class Action:
    m_r: int
    m_t: int
    beta_r: int
    beta_t: int
    passive: bool = False


DEFAULT_CONFIG = OpticsConfig()
DEFAULT_CONDITIONS = Conditions()


def _headlamps(vehicle: VehiclePose, config: OpticsConfig) -> tuple[Point3, Point3]:
    fx, fy = vehicle.forward
    half_spacing = config.lamp_spacing_m / 2.0
    return (
        (vehicle.x - half_spacing * fy, vehicle.y + half_spacing * fx, config.headlamp_height_m),
        (vehicle.x + half_spacing * fy, vehicle.y - half_spacing * fx, config.headlamp_height_m),
    )


def _receiver(vehicle: VehiclePose, config: OpticsConfig) -> Point3:
    return vehicle.x, vehicle.y, config.receiver_height_m


def _intersects_box(
    start: Point3, end: Point3, lower: Point3, upper: Point3,
) -> bool:
    """Slab test with open ray endpoints in the box's coordinate frame."""
    t_min, t_max = 1e-8, 1.0 - 1e-8
    for start_j, end_j, low_j, high_j in zip(start, end, lower, upper):
        delta = end_j - start_j
        if abs(delta) < 1e-12:
            if start_j < low_j or start_j > high_j:
                return False
            continue
        first, last = sorted(((low_j - start_j) / delta, (high_j - start_j) / delta))
        t_min, t_max = max(t_min, first), min(t_max, last)
        if t_min > t_max:
            return False
    return True


def _intersects_vehicle(start: Point3, end: Point3, vehicle: VehiclePose) -> bool:
    fx, fy = vehicle.forward

    def to_vehicle_frame(point: Point3) -> Point3:
        dx, dy = point[0] - vehicle.x, point[1] - vehicle.y
        return dx * fx + dy * fy, -dx * fy + dy * fx, point[2]

    # FCD x/y identifies the front centre, so the vehicle body lies behind it.
    half_width = vehicle.width / 2.0
    return _intersects_box(
        to_vehicle_frame(start), to_vehicle_frame(end),
        (-vehicle.length, -half_width, 0.0), (0.0, half_width, vehicle.height),
    )


def _clear(start: Point3, end: Point3, buildings: tuple[Prism, ...],
           blockers: tuple[VehiclePose, ...]) -> bool:
    return (
        not any(_intersects_box(
            start, end, (building.xmin, building.ymin, 0.0),
            (building.xmax, building.ymax, building.height),
        ) for building in buildings)
        and not any(_intersects_vehicle(start, end, vehicle) for vehicle in blockers)
    )


def direct_clear(
    tx: VehiclePose, rx: VehiclePose, blockers: Iterable[VehiclePose], scene: Scene,
    static_only: bool = True, config: OpticsConfig = DEFAULT_CONFIG,
) -> bool:
    """Visibility of at least one direct headlamp ray, before optical FOV.

    By default the study's NLoS inclusion rule uses fixed buildings so every
    policy is scored on the same windows. Mobile occlusion can be included
    separately. A clear geometric ray is not a direct-link performance claim.
    """
    others = () if static_only else tuple(
        vehicle for vehicle in blockers if vehicle.vehicle_id not in (tx.vehicle_id, rx.vehicle_id)
    )
    receiver = _receiver(rx, config)
    return any(_clear(lamp, receiver, scene.buildings, others) for lamp in _headlamps(tx, config))


def _pointing_cosine(point: Point3, target: Point3, axis: tuple[float, float]) -> float:
    distance = math.dist(point, target)
    if distance == 0.0:
        return 0.0
    return max(-1.0, min(1.0, ((target[0] - point[0]) * axis[0]
                              + (target[1] - point[1]) * axis[1]) / distance))


def hop_geometry(
    tx: VehiclePose, rx: VehiclePose, scene: Scene, config: OpticsConfig = DEFAULT_CONFIG,
) -> HopGeometry:
    """Nominal geometric features evaluated at the front headlamp midpoint."""
    lamp = (tx.x, tx.y, config.headlamp_height_m)
    panel = scene.panel_xyz
    receiver = _receiver(rx, config)
    return HopGeometry(
        math.dist(lamp, panel), math.dist(receiver, panel),
        _pointing_cosine(lamp, panel, tx.forward),
        _pointing_cosine(receiver, panel, rx.forward),
        abs(_pointing_cosine(lamp, panel, scene.normal)),
        abs(_pointing_cosine(receiver, panel, scene.normal)),
    )


def _panel_side(point: Point3, scene: Scene) -> float:
    nx, ny = scene.normal
    return (point[0] - scene.panel_xyz[0]) * nx + (point[1] - scene.panel_xyz[1]) * ny


def _hop_response(distance: float, direction_cos: float, panel_cos: float,
                  extinction: float, reference_distance_m: float) -> float:
    # Received optical power per hop: inverse square spread, a simple angular
    # response, panel projection, and Beer-Lambert atmospheric attenuation.
    return (
        (reference_distance_m / max(1.0, distance)) ** 2
        * direction_cos * math.sqrt(panel_cos) * math.exp(-extinction * distance)
    )


def _synthetic_corrections(
    geometry: HopGeometry, tx: VehiclePose, conditions: Conditions,
) -> tuple[float, float, float]:
    # These functions define synthetic mismatch deliberately. Two conditions
    # act as observable proxies, not calibrated sensor values or amplifier data.
    headlamp_pattern = 0.68 + 0.45 * geometry.tx_cos**2
    azimuth_dependency = 0.92 + 0.13 * math.sin(math.radians(tx.heading_deg) + 0.5)
    soiling_and_orientation = conditions.surface_scale ** (1.0 + 1.7 * (1.0 - geometry.panel_exit_cos))
    signal_scale = headlamp_pattern * azimuth_dependency * conditions.lamp_scale * soiling_and_orientation
    amplifier_noise_scale = 0.8 + 0.35 * conditions.ambient + 0.38 * (1.0 - geometry.panel_exit_cos)
    receiver_noise_scale = 1.0 + 0.25 * (1.0 - geometry.rx_cos) + 0.18 * conditions.ambient**2
    return signal_scale, amplifier_noise_scale, receiver_noise_scale


def _region_link(
    tx: VehiclePose, rx: VehiclePose, blockers: tuple[VehiclePose, ...],
    scene: Scene, conditions: Conditions, truth: bool, reflection: bool, config: OpticsConfig,
) -> Link:
    geometry = hop_geometry(tx, rx, scene, config)
    panel, receiver = scene.panel_xyz, _receiver(rx, config)
    others = tuple(vehicle for vehicle in blockers if vehicle.vehicle_id not in (tx.vehicle_id, rx.vehicle_id))
    receiver_noise = config.receiver_floor * (0.5 + 0.5 * conditions.ambient)
    min_rx_cos = math.cos(math.radians(config.receiver_half_angle_deg))
    min_tx_cos = math.cos(math.radians(config.headlamp_half_angle_deg))
    if geometry.rx_cos <= min_rx_cos or not _clear(panel, receiver, scene.buildings, others):
        return Link(0.0, 0.0, receiver_noise)

    incoming = 0.0
    for lamp in _headlamps(tx, config):
        side_product = _panel_side(lamp, scene) * _panel_side(receiver, scene)
        if (reflection and side_product <= 0) or (not reflection and side_product >= 0):
            continue
        tx_cos = _pointing_cosine(lamp, panel, tx.forward)
        if tx_cos > min_tx_cos and _clear(lamp, panel, scene.buildings, others):
            incoming += 0.5 * _hop_response(
                math.dist(lamp, panel), tx_cos,
                abs(_pointing_cosine(lamp, panel, scene.normal)), conditions.extinction,
                config.reference_distance_m,
            )
    if incoming == 0:
        return Link(0.0, 0.0, receiver_noise)
    outgoing = _hop_response(
        geometry.rx_distance, geometry.rx_cos, geometry.panel_exit_cos,
        conditions.extinction, config.reference_distance_m,
    )
    signal_scale, amp_noise_scale, receiver_noise_scale = (1.0, 1.0, 1.0)
    if truth:
        signal_scale, amp_noise_scale, receiver_noise_scale = _synthetic_corrections(
            geometry, tx, conditions,
        )
    return Link(
        a=config.reference_snr_a * (incoming * outgoing * signal_scale) ** 2,
        b=config.reference_amp_b * outgoing**2 * amp_noise_scale,
        d=receiver_noise * receiver_noise_scale,
    )


def channel_pair(
    tx: VehiclePose, rx_r: VehiclePose, rx_t: VehiclePose,
    blockers: Iterable[VehiclePose], scene: Scene,
    conditions: Conditions = DEFAULT_CONDITIONS, truth: bool = False,
    config: OpticsConfig = DEFAULT_CONFIG,
) -> LinkPair:
    """Evaluate the reflection and transmission paths for one traffic state.

    Use the complete synthetic environment to obtain reference coefficients.
    Supply only observable positions/conditions to the controller's model.
    Reflection and transmission here both assume feasible tile redirection
    within basic angular limits, rather than solving for physical tile angles.
    """
    obstacles = tuple(blockers)
    return LinkPair(
        _region_link(tx, rx_r, obstacles, scene, conditions, truth, True, config),
        _region_link(tx, rx_t, obstacles, scene, conditions, truth, False, config),
    )


def snr(link: Link, m: int, beta: float, passive: bool = False) -> float:
    """Manuscript Eq. 21. Active gain 1 still uses the active-noise model."""
    if type(m) is not int or m < 0 or not math.isfinite(beta) or beta < 0:
        raise ValueError("invalid element count or gain")
    beta_squared = beta**2
    amp_noise = 0.0 if passive else link.b * m * beta_squared
    return (link.a * m**2 * beta_squared) / (amp_noise + link.d)


def rate_mbps(
    link: Link, m: int, beta: float, config: OpticsConfig = DEFAULT_CONFIG,
    passive: bool = False,
) -> float:
    """High-SNR IM/DD capacity proxy used by the manuscript, in Mbps."""
    return config.bandwidth_mhz / (2.0 * math.log(2.0)) * math.log1p(
        IMDD_SCALE * snr(link, m, beta, passive),
    )


def required_snr(target_mbps: float, config: OpticsConfig = DEFAULT_CONFIG) -> float:
    """Manuscript Eq. 26 with target and bandwidth in compatible mega units."""
    if not math.isfinite(target_mbps) or not 0 <= target_mbps / config.bandwidth_mhz < 100:
        raise ValueError("invalid target rate")
    return math.expm1(2.0 * math.log(2.0) * target_mbps / config.bandwidth_mhz) / IMDD_SCALE


def required_elements(
    link: Link, beta: float, target_mbps: float, config: OpticsConfig = DEFAULT_CONFIG,
    passive: bool = False,
) -> int | None:
    """Manuscript Eq. 30 for one gain, bounded by the panel's element budget.

    Return None if even the whole panel cannot meet the positive target from
    this link, including when geometric blockage sets the signal to zero.
    """
    threshold = required_snr(target_mbps, config)
    if not math.isfinite(beta) or beta < 0:
        raise ValueError("invalid gain")
    if threshold == 0:
        return 0
    if snr(link, config.max_elements, beta, passive) < threshold:
        return None
    beta_squared = beta**2
    quadratic = link.a * beta_squared
    linear = 0.0 if passive else threshold * link.b * beta_squared
    constant = threshold * link.d
    # Divide before summing. hypot avoids squaring an already large linear term.
    scaled_linear = linear / (2.0 * quadratic)
    root = scaled_linear + math.hypot(scaled_linear, math.sqrt(constant / quadratic))
    count = min(config.max_elements, max(1, math.ceil(root)))
    # Rate tests above/below the rounded root handle tiny roundoff at integer
    # roots and preserve the same inequality used by the model verifier.
    while count > 1 and snr(link, count - 1, beta, passive) >= threshold:
        count -= 1
    while count < config.max_elements and snr(link, count, beta, passive) < threshold:
        count += 1
    return count


def action_cost(action: Action, config: OpticsConfig = DEFAULT_CONFIG) -> float:
    """Paper's normalized resource preference, not an electrical-energy measure."""
    element_cost = (action.m_r + action.m_t) / config.max_elements
    gain_cost = (action.beta_r + action.beta_t - 2) / max(1, config.max_gain - 1)
    return config.count_weight * element_cost + (1.0 - config.count_weight) * gain_cost


def optimize(
    pair: LinkPair, config: OpticsConfig = DEFAULT_CONFIG, passive: bool = False,
) -> Action | None:
    """Solve the paper's static uniform-element problem via exact enumeration.

    The passive reference fixes unity optical gain and sets amplifier noise to
    zero. Unity transmission/reflection efficiency is an idealized reference.
    """
    levels = range(1, 2 if passive else config.max_gain + 1)
    candidates_r = [
        (beta, required_elements(pair.r, beta, config.target_r_mbps, config, passive))
        for beta in levels
    ]
    candidates_t = [
        (beta, required_elements(pair.t, beta, config.target_t_mbps, config, passive))
        for beta in levels
    ]
    best: Action | None = None
    best_key = (math.inf, math.inf, math.inf, math.inf, math.inf)
    for beta_r, m_r in candidates_r:
        if m_r is None:
            continue
        for beta_t, m_t in candidates_t:
            if m_t is None or m_r + m_t > config.max_elements:
                continue
            action = Action(m_r, m_t, beta_r, beta_t, passive)
            key = (action_cost(action, config), m_r + m_t, beta_r + beta_t, beta_r, beta_t)
            if key < best_key:
                best, best_key = action, key
    return best


def action_rates(
    pair: LinkPair, action: Action | None, config: OpticsConfig = DEFAULT_CONFIG,
) -> tuple[float, float]:
    if action is None:
        return 0.0, 0.0
    if (
        min(action.m_r, action.m_t) < 0 or action.m_r + action.m_t > config.max_elements
        or not 1 <= action.beta_r <= config.max_gain or not 1 <= action.beta_t <= config.max_gain
        or action.passive and (action.beta_r != 1 or action.beta_t != 1)
    ):
        raise ValueError("action outside the available STAR-RIS hardware domain")
    return (
        rate_mbps(pair.r, action.m_r, action.beta_r, config, action.passive),
        rate_mbps(pair.t, action.m_t, action.beta_t, config, action.passive),
    )


def meets_target(
    pair: LinkPair, action: Action | None, config: OpticsConfig = DEFAULT_CONFIG,
) -> tuple[bool, bool]:
    r, t = action_rates(pair, action, config)
    return r + 1e-12 >= config.target_r_mbps, t + 1e-12 >= config.target_t_mbps
