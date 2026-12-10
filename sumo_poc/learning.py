"""Small regressors for testing optical channel correction and forecasting.

The caller owns the split into independent traffic runs, constructs features
from information available at decision time, and keeps any calibration runs
separate from the final evaluation. Both models fit directly to the supplied
targets (for example, log-gain residuals) and never use optimizer labels.
"""

from __future__ import annotations

import math
import random
from collections.abc import Sequence


Feature = Sequence[float]


def _solve_positive_definite(matrix: list[list[float]], rhs: list[float]) -> list[float]:
    """Solve a symmetric system by Cholesky decomposition."""
    size = len(rhs)
    lower = [[0.0] * size for _ in range(size)]
    for row in range(size):
        for column in range(row + 1):
            value = matrix[row][column] - math.fsum(
                lower[row][k] * lower[column][k] for k in range(column)
            )
            lower[row][column] = (
                math.sqrt(value) if row == column else value / lower[column][column]
            )

    intermediate = [0.0] * size
    for row in range(size):
        subtotal = math.fsum(lower[row][k] * intermediate[k] for k in range(row))
        intermediate[row] = (rhs[row] - subtotal) / lower[row][row]

    coefficients = [0.0] * size
    for row in reversed(range(size)):
        subtotal = math.fsum(lower[k][row] * coefficients[k] for k in range(row + 1, size))
        coefficients[row] = (intermediate[row] - subtotal) / lower[row][row]
    return coefficients


class RidgeRegressor:
    """Ridge regression with an unpenalized intercept and train-only scaling.

    The objective is mean squared error plus alpha times the squared L2 norm
    of the coefficients other than the intercept.
    """

    def __init__(self, alpha: float = 0.1) -> None:
        if not math.isfinite(alpha) or alpha <= 0:
            raise ValueError("alpha must be finite and positive")
        self.alpha = alpha
        self._means: list[float] = []
        self._scales: list[float] = []
        self._hidden_layer: list[tuple[list[float], float]] = []
        self._coefficients: list[float] = []

    def _make_hidden_layer(self, feature_count: int) -> list[tuple[list[float], float]]:
        return []

    @staticmethod
    def _design_row(
        features: Feature,
        means: list[float],
        scales: list[float],
        hidden_layer: list[tuple[list[float], float]],
    ) -> list[float]:
        scaled = [(value - mean) / scale for value, mean, scale in zip(features, means, scales)]
        hidden = [
            math.tanh(bias + sum(weight * value for weight, value in zip(weights, scaled)))
            for weights, bias in hidden_layer
        ]
        return [1.0, *scaled, *hidden]

    def fit(self, features: Sequence[Feature], labels: Sequence[float]) -> RidgeRegressor:
        if len(features) == 0 or len(features) != len(labels):
            raise ValueError("fit requires equally many non-empty feature rows and labels")
        feature_count = len(features[0])
        if feature_count == 0 or any(len(row) != feature_count for row in features):
            raise ValueError("all feature rows must have the same positive width")
        if any(not math.isfinite(x) for row in features for x in row) or any(
            not math.isfinite(y) for y in labels
        ):
            raise ValueError("features and labels must be finite")

        count = len(labels)
        means = [math.fsum(column) / count for column in zip(*features)]
        scales = [
            math.sqrt(math.fsum((row[j] - mean) ** 2 for row in features) / count) or 1.0
            for j, mean in enumerate(means)
        ]
        hidden_layer = self._make_hidden_layer(feature_count)
        width = 1 + feature_count + len(hidden_layer)
        gram = [[0.0] * width for _ in range(width)]
        rhs = [0.0] * width
        for features_row, target in zip(features, labels):
            design_row = self._design_row(features_row, means, scales, hidden_layer)
            # The Cholesky solver only reads the lower triangle.
            for j, value in enumerate(design_row):
                rhs[j] += value * target
                for k in range(j + 1):
                    gram[j][k] += value * design_row[k]
        for j in range(1, width):
            gram[j][j] += count * self.alpha

        self._coefficients = _solve_positive_definite(gram, rhs)
        self._means = means
        self._scales = scales
        self._hidden_layer = hidden_layer
        return self

    def predict(self, features: Feature) -> float:
        if not self._coefficients:
            raise RuntimeError("fit must be called before predict")
        if len(features) != len(self._means) or any(not math.isfinite(x) for x in features):
            raise ValueError("prediction requires one finite value per fitted feature")
        design_row = self._design_row(features, self._means, self._scales, self._hidden_layer)
        return math.fsum(value * weight for value, weight in zip(design_row, self._coefficients))


class NonlinearRegressor(RidgeRegressor):
    """A fixed random tanh feature map with a learned regularized output.

    Linear inputs are also retained. The seed fixes the hidden projection;
    training fits the output coefficients and feature scaling from the data.
    """

    def __init__(self, alpha: float = 0.1, hidden_units: int = 24, seed: int = 0) -> None:
        super().__init__(alpha)
        if not isinstance(hidden_units, int) or hidden_units < 1:
            raise ValueError("hidden_units must be a positive integer")
        self.hidden_units = hidden_units
        self.seed = seed

    def _make_hidden_layer(self, feature_count: int) -> list[tuple[list[float], float]]:
        generator = random.Random(self.seed)
        weight_scale = 1.0 / math.sqrt(feature_count)
        return [
            (
                [generator.gauss(0.0, weight_scale) for _ in range(feature_count)],
                generator.uniform(-1.0, 1.0),
            )
            for _ in range(self.hidden_units)
        ]


def lower_residual_quantile(
    targets: Sequence[float], predictions: Sequence[float], q: float = 0.10
) -> float:
    """Return an empirical residual quantile from separate calibration runs.

    Add this signed value to point predictions to obtain a lower estimate
    at a small q. The estimate is descriptive and carries no universal
    coverage guarantee, particularly on correlated or shifted trajectories.
    """
    if len(targets) == 0 or len(targets) != len(predictions):
        raise ValueError("supply equally many non-empty targets and predictions")
    if not 0 < q < 1:
        raise ValueError("q must be strictly between 0 and 1")
    residuals = sorted(target - prediction for target, prediction in zip(targets, predictions))
    if any(not math.isfinite(residual) for residual in residuals):
        raise ValueError("residuals must be finite")
    rank = math.ceil(q * len(residuals))
    return residuals[rank - 1]
