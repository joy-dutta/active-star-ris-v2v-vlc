"""Compare link estimators on the same causal vehicular VLC observations.

Targets are natural-log effective SNR ratios, measured or synthesized at the
specified calibration action by the caller. The caller owns the episode split
and makes measurements available only after they have arrived. Extrapolating
an inferred scale from the calibration action to other actions is a modeling
assumption. The fitted scales and margins confer no reliability guarantee.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from .learning import NonlinearRegressor, RidgeRegressor, lower_residual_quantile


@dataclass(frozen=True, slots=True)
class LinkFeatures:
    """Projected geometry, current condition estimates, and an available pilot.

    Distances are metres and age is seconds. A valid pilot supplies its log
    instantaneous SNR ratio relative to the nominal model at the pilot action
    and measurement time. Use finite placeholders for unavailable pilots.
    """

    tx_distance: float
    rx_distance: float
    tx_cos: float
    rx_cos: float
    panel_entry_cos: float
    panel_exit_cos: float
    ambient: float
    extinction: float
    lamp_proxy: float
    surface_proxy: float
    pilot_log_ratio: float
    pilot_age_s: float
    pilot_valid: bool


Observations = LinkFeatures | Sequence[float]


def _observations(row: Observations) -> LinkFeatures:
    if not isinstance(row, LinkFeatures):
        if len(row) != 13:
            raise ValueError("expected 13 features in LinkFeatures order")
        row = LinkFeatures(*row)
    if not all(math.isfinite(value) for value in (
        row.tx_distance, row.rx_distance, row.tx_cos, row.rx_cos,
        row.panel_entry_cos, row.panel_exit_cos, row.ambient, row.extinction,
        row.lamp_proxy, row.surface_proxy, row.pilot_log_ratio, row.pilot_age_s,
        row.pilot_valid,
    )):
        raise ValueError("all observations must be finite")
    if row.tx_distance <= 0 or row.rx_distance <= 0:
        raise ValueError("projected distances must be positive")
    if min(row.ambient, row.lamp_proxy, row.surface_proxy) <= 0:
        raise ValueError("ambient, lamp, and surface proxies must be positive")
    if row.extinction < 0 or row.pilot_age_s < 0 or row.pilot_valid not in (0, 1):
        raise ValueError("invalid extinction, pilot age, or pilot-valid flag")
    return row


def _recent_pilot(row: LinkFeatures, time_constant: float) -> tuple[float, float]:
    freshness = math.exp(-row.pilot_age_s / time_constant) if row.pilot_valid else 0.0
    return freshness, freshness * row.pilot_log_ratio


def _physical_basis(row: LinkFeatures, time_constant: float) -> list[float]:
    """Shared basis with attenuation, angular, background and pilot terms."""
    tx_off_axis = 1.0 - row.tx_cos
    rx_off_axis = 1.0 - row.rx_cos
    entry_off_axis = 1.0 - row.panel_entry_cos
    exit_off_axis = 1.0 - row.panel_exit_cos
    surface = math.log(row.surface_proxy)
    freshness, recent_pilot = _recent_pilot(row, time_constant)
    # The angular hinges are generic roll-off terms, independent of the
    # synthetic reference's beam profile and any undisclosed scene factors.
    return [
        math.log(row.tx_distance),
        math.log(row.rx_distance),
        row.extinction * row.tx_distance,
        row.extinction * row.rx_distance,
        tx_off_axis,
        tx_off_axis**2,
        max(0.0, 0.70 - row.tx_cos),
        max(0.0, 0.40 - row.tx_cos),
        rx_off_axis,
        rx_off_axis**2,
        max(0.0, 0.50 - row.rx_cos),
        entry_off_axis,
        exit_off_axis,
        math.log(row.lamp_proxy),
        surface,
        surface * exit_off_axis,
        math.log(row.ambient),
        row.ambient**2,
        row.ambient * rx_off_axis,
        float(row.pilot_valid),
        freshness,
        recent_pilot,
        recent_pilot * tx_off_axis,
        recent_pilot * rx_off_axis,
    ]


class LinkMarginEstimator:
    """Return a log-SNR correction with an optional empirical lower margin.

    The pilot method uses a fixed exponentially aged pilot innovation. The
    physical method fits ridge coefficients on a physics-informed basis.
    The learned method adds nonlinear interactions to that same basis through
    fixed seeded tanh features and learned output weights. The methods
    consume the same input interface. The fitted models and empirical margins
    use separate data when the caller supplies independent runs for each.
    """

    def __init__(
        self,
        method: str,
        *,
        alpha: float = 0.05,
        hidden_units: int = 24,
        seed: int = 0,
        pilot_time_constant_s: float = 0.75,
    ) -> None:
        if method not in ("pilot", "physical", "learned"):
            raise ValueError("method must be pilot, physical, or learned")
        if not math.isfinite(pilot_time_constant_s) or pilot_time_constant_s <= 0:
            raise ValueError("pilot_time_constant_s must be finite and positive")
        self.method = method
        self.pilot_time_constant_s = pilot_time_constant_s
        self._model: RidgeRegressor | None = None
        if method == "physical":
            self._model = RidgeRegressor(alpha=alpha)
        if method == "learned":
            self._model = NonlinearRegressor(alpha=alpha, hidden_units=hidden_units, seed=seed)
        self._varying_terms: tuple[int, ...] = ()
        self._margin: float | None = None
        self._fitted = False

    @property
    def margin(self) -> float:
        if self._margin is None:
            raise RuntimeError("calibrate on separate runs before using the lower margin")
        return self._margin

    def fit(
        self,
        features: Sequence[Observations],
        labels: Sequence[float],
    ) -> LinkMarginEstimator:
        if len(features) == 0 or len(features) != len(labels):
            raise ValueError("fit requires equally many non-empty feature rows and labels")
        if any(not math.isfinite(y) for y in labels):
            raise ValueError("labels must be finite")
        observed_rows = [_observations(row) for row in features]
        if self._model is not None:
            basis = [_physical_basis(row, self.pilot_time_constant_s) for row in observed_rows]
            # Disable basis terms with no variation in training. Otherwise an
            # unseen nonzero value could enter a random hidden projection even
            # though no training observation informed that term's effect.
            self._varying_terms = tuple(
                j for j, values in enumerate(zip(*basis)) if max(values) - min(values) > 1e-10
            )
            self._model.fit([self._select_terms(row) for row in basis], labels)
        self._margin = None
        self._fitted = True
        return self

    def calibrate(
        self,
        features: Sequence[Observations],
        labels: Sequence[float],
        q: float = 0.10,
    ) -> LinkMarginEstimator:
        predictions = [self.predict(row, conservative=False) for row in features]
        # A positive quantile is not used to increase the point estimate.
        self._margin = min(0.0, lower_residual_quantile(labels, predictions, q))
        return self

    def predict(self, features: Observations, conservative: bool = True) -> float:
        if not self._fitted:
            raise RuntimeError("fit must be called before predict")
        row = _observations(features)
        if self._model is None:
            _, point = _recent_pilot(row, self.pilot_time_constant_s)
        else:
            basis = _physical_basis(row, self.pilot_time_constant_s)
            point = self._model.predict(self._select_terms(basis))
        return point + self.margin if conservative else point

    def _select_terms(self, basis: Sequence[float]) -> list[float]:
        # Preserve the intercept-only case in the shared regressor interface.
        return [basis[index] for index in self._varying_terms] or [0.0]
