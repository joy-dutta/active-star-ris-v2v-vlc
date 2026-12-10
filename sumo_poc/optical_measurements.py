"""Measured headlamp angular input and its held-out fit checks."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
from scipy.interpolate import RegularGridInterpolator


UMTRI = Path(__file__).parent / "reference_data" / "umtri_2019_led_low_beam.csv"
UMTRI_URL = "https://deepblue.lib.umich.edu/bitstream/handle/2027.42/154777/UMTRI-2019-5.pdf?sequence=1"
PERCENTILES = (25, 50, 75)


def power_db(x):
    return 10 * np.log10(x)


def errors(reference, estimate):
    difference = estimate - reference
    return dict(samples=len(difference), rmse_db=float(np.sqrt(np.mean(difference**2))),
                mae_db=float(np.mean(np.abs(difference))),
                p95_abs_db=float(np.quantile(np.abs(difference), .95)),
                signed_mean_db=float(np.mean(difference)))


class LampTable:
    """UMTRI 2019 Table 2. Each percentile is a pointwise summary, not a lamp."""

    def __init__(self, path=UMTRI):
        table = np.genfromtxt(path, delimiter=",", names=True)
        self.elevation = np.unique(table['elevation_deg'])
        self.azimuth = np.unique(table['azimuth_deg'])
        n = len(self.elevation) * len(self.azimuth)
        assert len(table) == n == 925
        order = np.lexsort((table['azimuth_deg'], table['elevation_deg']))
        origin = (int(np.searchsorted(self.elevation, 0)), int(np.searchsorted(self.azimuth, 0)))
        self.cd = {}
        self.relative = {}
        self.calibration_rows = np.isclose(self.elevation, np.round(self.elevation))
        self._interpolators = {}
        for percentile in PERCENTILES:
            intensity = table[f'p{percentile}_cd'][order].reshape(len(self.elevation), len(self.azimuth))
            self.cd[percentile] = intensity
            self.relative[percentile] = intensity / intensity[origin]
            for family, mask in (('measured_grid', np.ones_like(self.elevation, dtype=bool)),
                                 ('fit_grid', self.calibration_rows)):
                self._interpolators[family, percentile] = RegularGridInterpolator(
                    (self.elevation[mask], self.azimuth), np.log(self.relative[percentile][mask]),
                    bounds_error=False, fill_value=np.nan,
                )

    def evaluate(self, azimuth, elevation, family='measured_grid', percentile=50):
        coords = np.stack((elevation, azimuth), axis=-1)
        if family == 'manuscript_angle':
            valid = ((azimuth >= self.azimuth[0]) & (azimuth <= self.azimuth[-1]) &
                     (elevation >= self.elevation[0]) & (elevation <= self.elevation[-1]))
            return np.where(valid, np.exp(draft_shape(azimuth, elevation) / .0175), np.nan)
        return np.exp(self._interpolators[family, percentile](coords))

    def validate_angles(self):
        azimuth, elevation = np.meshgrid(self.azimuth, self.elevation)
        calibration = np.broadcast_to(self.calibration_rows[:, None], azimuth.shape)
        basis = draft_shape(azimuth, elevation)
        prediction = self.evaluate(azimuth, elevation, family='fit_grid')
        rows, summary = [], []
        for percentile in PERCENTILES:
            measured = self.relative[percentile]
            x, y = basis[calibration], np.log(measured[calibration])
            inverse_rho = max(0., float(np.dot(x, y) / np.dot(x, x)))
            all_predictions = {
                'draft_rho_0.0175': np.exp(basis / .0175),
                'draft_rho_refit': np.exp(basis * inverse_rho),
                'coarsened_photometry': prediction if percentile == 50 else self.evaluate(
                    azimuth, elevation, family='fit_grid', percentile=percentile),
            }
            for model, estimates in all_predictions.items():
                actual, estimated = power_db(measured), power_db(estimates)
                for name, mask in (('all_heldout', ~calibration),
                                   ('near_cutoff', (~calibration) & (np.abs(elevation) <= 1.))):
                    summary.append(dict(percentile=percentile, model=model, subset=name,
                                        **errors(actual[mask], estimated[mask])))
                rows.extend(dict(percentile=percentile, azimuth_deg=a, elevation_deg=e, model=model,
                                 actual_relative_dB=v, predicted_relative_dB=p)
                            for a, e, v, p in zip(azimuth[~calibration], elevation[~calibration],
                                                  actual[~calibration], estimated[~calibration], strict=True))
        return rows, summary


def draft_shape(azimuth, elevation):
    """Natural log of Eq. (9)'s relative angular term at constant range, times rho."""
    azimuth, elevation = np.radians(azimuth), np.radians(elevation)
    return np.log(np.cos(azimuth) * np.cos(elevation)) - .5 * np.abs(np.sin(elevation))
