"""Tree and neural baselines for link correction on a CPU."""

from __future__ import annotations

from copy import deepcopy

import numpy as np
from sklearn.ensemble import HistGradientBoostingRegressor, RandomForestRegressor
from sklearn.preprocessing import StandardScaler


class DenseRegressor:
    """Fully connected network with affine BN, ReLU and a linear output.

    At inference, fold batch normalization into the dense layers.
    """

    def __init__(self, hidden, seed, epochs):
        self.hidden = hidden
        self.seed = seed
        self.epochs = epochs

    def _loss(self, prediction, target):
        error = prediction - target
        loss = np.square(error).sum(axis=1).mean()
        gradient = 2.0 * error / len(target)
        return float(loss), gradient

    @staticmethod
    def _fold(layers):
        weights = []
        for weight, scale, offset, mean, var in layers[:-1]:
            effective = scale / np.sqrt(var + 1e-5)
            weights.append((weight * effective, offset - mean * effective))
        return [*weights, tuple(layers[-1])]

    @staticmethod
    def _predict(x, weights):
        for weight, bias in weights[:-1]:
            x = np.maximum(0., x @ weight + bias)
        weight, bias = weights[-1]
        return x @ weight + bias

    def _batch(self, x, y, layers):
        activations = []
        for weight, scale, offset, mean, var in layers[:-1]:
            linear = x @ weight
            centered = linear - linear.mean(axis=0)
            variance = np.square(centered).mean(axis=0)
            mean += .1 * (linear.mean(axis=0) - mean)
            var += .1 * (variance - var)
            inv_sd = 1.0 / np.sqrt(variance + 1e-5)
            normalized = centered * inv_sd
            active = normalized * scale + offset
            activations.append((x, normalized, inv_sd, active > 0))
            x = np.maximum(0., active)
        weight, bias = layers[-1]
        _, grad = self._loss(x @ weight + bias, y)
        gradients = [(x.T @ grad, grad.sum(axis=0))]
        grad = grad @ weight.T
        for (weight, scale, *_), (previous, normalized, inv_sd, mask) in zip(
            reversed(layers[:-1]), reversed(activations), strict=True,
        ):
            grad *= mask
            grad_scale = (grad * normalized).sum(axis=0)
            grad_offset = grad.sum(axis=0)
            dz = inv_sd * scale * (grad - grad_offset / len(y) - normalized * grad_scale / len(y))
            gradients.append((previous.T @ dz, grad_scale, grad_offset))
            grad = dz @ weight.T
        return [gradient for layer in reversed(gradients) for gradient in layer]

    def fit(self, x, y, x_val, y_val):
        rng = np.random.default_rng(self.seed)
        scaler = StandardScaler().fit(x)
        x = scaler.transform(x).astype(np.float32)
        x_val = scaler.transform(x_val).astype(np.float32)
        y = y.astype(np.float32).reshape(len(x), -1)
        y_val = y_val.astype(np.float32).reshape(len(x_val), -1)
        self.output_dim = y.shape[1]
        sizes = (x.shape[1], *self.hidden)
        layers = [
            [rng.standard_normal((a, b), dtype=np.float32) * np.sqrt(np.float32(2 / a)),
             np.ones(b, np.float32), np.zeros(b, np.float32), np.zeros(b, np.float32),
             np.ones(b, np.float32)]
            for a, b in zip(sizes[:-1], sizes[1:], strict=True)
        ]
        layers.append([rng.standard_normal((sizes[-1], self.output_dim), dtype=np.float32) * .025,
                       np.zeros(self.output_dim, np.float32)])
        params = [parameter for layer in layers[:-1] for parameter in layer[:3]] + layers[-1]
        velocity = [np.zeros_like(p) for p in params]
        squared = [np.zeros_like(p) for p in params]
        self.history = []
        best, learning_rate, stalls, step = np.inf, .001, 0, 0
        for epoch in range(1, self.epochs + 1):
            order = rng.permutation(len(x))
            for start in range(0, len(x), 128):
                selection = order[start:start + 128]
                grads = self._batch(x[selection], y[selection], layers)
                step += 1
                factor = learning_rate * (1. - .999**step)**.5 / (1. - .9**step)
                for p, first, second, grad in zip(params, velocity, squared, grads, strict=True):
                    first += .1 * (grad - first)
                    second += .001 * (np.square(grad) - second)
                    p -= factor * first / (np.sqrt(second) + 1e-8 * (1. - .999**step)**.5)
            weights = self._fold(layers)
            loss, _ = self._loss(self._predict(x_val, weights), y_val)
            if not np.isfinite(loss):
                raise FloatingPointError(f"Network diverged at epoch {epoch}")
            self.history.append((epoch, learning_rate, loss))
            if loss < best:
                best, stalls = loss, 0
                self.weights = deepcopy(weights)
                self.best_epoch = epoch
            else:
                stalls += 1
                if stalls == 8:
                    learning_rate *= .5
                    stalls = 0
        first_weight, first_bias = self.weights[0]
        folded = first_weight / scaler.scale_[:, None]
        self.weights[0] = (folded.astype(np.float32), (first_bias - scaler.mean_ @ folded).astype(np.float32))
        return self

    def predict(self, x):
        output = self._predict(np.asarray(x, dtype=np.float32), self.weights)
        return output[:, 0] if self.output_dim == 1 else output


def model_candidates(seed):
    """Candidate grids are fixed before scoring and small enough for a CPU."""
    for leaf in (5, 20):
        yield "random_forest", f"64 trees, min leaf={leaf}", RandomForestRegressor(
            n_estimators=64, min_samples_leaf=leaf, n_jobs=1, random_state=seed,
        )
    for leaves in (15, 31):
        booster = HistGradientBoostingRegressor(
            max_leaf_nodes=leaves, max_iter=120, learning_rate=.08, l2_regularization=.2,
            early_stopping=False, random_state=seed,
        )
        yield "boosted_trees", f"120 rounds, max leaves={leaves}", booster
    yield "small_mlp", "24 hidden units", DenseRegressor((24,), seed, 180)
    yield "dnn", "128-128-64 hidden units", DenseRegressor((128, 128, 64), seed, 300)
