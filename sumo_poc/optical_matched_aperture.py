"""Shared settings and pose checks for the paired per-tile tests."""

import math

import numpy as np

from . import optical_rays as rays, optics


BUDGETS = (1024, 4096)
BEAM = rays.OutputBeam(half_power_deg=3., aim_error_deg=2.)
GAIN = 10
TILE_NOISE_W = 0.1e-6
GUARD_DB = 6.0
PRIMARY_TARGET = 2.0


def nlos(geometry, config):
    return all(not optics.direct_clear(geometry.tx, target, (), geometry.scene, config=config)
               for target in geometry.targets)


def explain_geometry(models, g):
    model = models[-1]
    panel = g.scene.panel_xyz
    cx, cy, cz = panel
    fx, fy = g.tx.forward
    dx, dy = cx - g.tx.x, cy - g.tx.y
    az = math.degrees(math.atan2(dx * fy - dy * fx, dx * fx + dy * fy))
    el = math.degrees(math.atan2(cz - model.config.headlamp_height_m, math.hypot(dx, dy)))
    ratio = float(model.table.evaluate(np.array([az]), np.array([el]))[0])
    metrics = dict(tx_x=g.tx.x, tx_y=g.tx.y, tx_heading_deg=g.tx.heading_deg,
                   panel_x=cx, panel_y=cy, panel_z=cz, tx_hop_m=math.hypot(dx, dy, cz - model.config.headlamp_height_m),
                   headlamp_azimuth_deg=az, headlamp_elevation_deg=el, centre_median_beam_relative=ratio)
    for b, car in zip(('r', 't'), g.targets, strict=True):
        x, y, z = optics._receiver(car, model.config)
        distance = math.dist(panel, (x, y, z))
        proj = ((cx - x) * car.forward[0] + (cy - y) * car.forward[1]) / distance
        metrics.update({f'{b}_x': x, f'{b}_y': y, f'{b}_heading_deg': car.heading_deg,
                        f'{b}_hop_m': distance, f'{b}_detector_angle_deg': math.degrees(math.acos(np.clip(proj, -1, 1)))})
    return metrics
