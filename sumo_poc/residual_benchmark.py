"""Fit and compare the link-estimation policies used by the two packet studies."""

from __future__ import annotations

from collections import defaultdict
from time import perf_counter_ns

import numpy as np

from . import validate
from .benchmark_models import DenseRegressor, model_candidates
from .validation_estimation import _physical_basis


SEED = 509
CAP = .75
DELAY = 3
CADENCE = 5


class BasisModel:
    """Map causal optical features to a scalar correction using the shared basis."""

    def __init__(self, regressor, active_columns):
        self.regressor = regressor
        self.active_columns = active_columns

    def predict_batch(self, features):
        return self.regressor.predict(basis(features)[:, self.active_columns])


class CachedModel:
    def __init__(self, model, features):
        if isinstance(model, BasisModel):
            values = model.predict_batch(features)
        else:
            values = [model.predict(row, conservative=False) for row in features]
        self.values = dict(zip(features, map(float, values), strict=True))

    def predict(self, features, conservative=False):
        return self.values[features]


def basis(features):
    return np.asarray([_physical_basis(row, .75) for row in features])


def labelled(episodes, estimates, eligible_only=False):
    rows = []
    for episode, sequence in zip(episodes, estimates, strict=True):
        for j, estimate in enumerate(sequence):
            when = j + DELAY
            if eligible_only and (when < validate.WARMUP or when >= len(episode.samples)
                                  or not episode.samples[when].eligibility):
                continue
            rows.extend((features, target) for features, target in zip(estimate.inputs, estimate.targets)
                        if target is not None)
    features, values = zip(*rows, strict=True)
    return features, np.asarray(values)


def fit_models(train, validation):
    rows, y = labelled(*train)
    val_rows, yv = labelled(*validation, eligible_only=True)
    x, xv = basis(rows), basis(val_rows)
    active = np.flatnonzero(np.ptp(x, axis=0) > 1e-10)
    x, xv = x[:, active], xv[:, active]
    models = validate.fitted(train[1])
    best_error, grid, history = {}, [], []
    for name, specification, model in model_candidates(SEED):
        start = perf_counter_ns()
        if isinstance(model, DenseRegressor):
            model.fit(x, y, xv, yv)
            for epoch, rate, loss in model.history:
                history.append(dict(model=name, epoch=epoch, learning_rate=rate, validation_loss=loss))
        else:
            model.fit(x, y)
        seconds = (perf_counter_ns() - start) / 1e9
        error = float(np.sqrt(np.mean(np.square(np.clip(model.predict(xv), -8, 8) - yv))))
        if name not in best_error or error < best_error[name]:
            models[name], best_error[name] = BasisModel(model, active), error
        grid.append(dict(method=name, candidate=specification, fit_seconds=seconds,
                         best_epoch=getattr(model, "best_epoch", None), validation_rmse=error))
        print(f"Optical {name}, {specification}: fit {seconds:.1f} s.", flush=True)
    return {"nominal": None, **models}, grid, history, len(y), len(yv)


def cache_models(models, estimates):
    features = tuple(dict.fromkeys(row for seq in estimates for state in seq for row in state.inputs))
    return {
        name: CachedModel(model, tuple(dict.fromkeys(validate.features_for(row, name) for row in features)))
        if model else None for name, model in models.items()
    }


def packet_score(episodes, estimates, models, margins, config, cap):
    packets, counts = [], []
    for episode, sequence in zip(episodes, estimates, strict=True):
        oracle = [validate.choose(sample.truth, config, cap) for sample in episode.samples]
        for name, margin in margins.items():
            messages, counters = validate.score(episode, sequence, models.get(name), name, margin,
                                               DELAY, CADENCE, config, cap, oracle)
            packets.extend(messages)
            counts.append(counters)
    return packets, counts


def tune_packets(data, models, config):
    grid, best = [], {}
    for margin in validate.MARGINS:
        packets, counts = packet_score(*data, models, dict.fromkeys(models, margin), config, CAP)
        for name in models:
            report = validate.group_report([p for p in packets if p["method"] == name],
                                           [c for c in counts if c["method"] == name])
            record = dict(method=name, margin=margin, **report)
            grid.append(record)
            key = (record["joint_expected"], -record["mean_panel_cost"])
            if name not in best or key > best[name][0]:
                best[name] = (key, margin)
    learned = [name for name in models if name not in ("nominal", "pilot", "physical_no_pilot", "physical")]
    winner = max(learned, key=lambda name: best[name][0])
    return {name: pair[1] for name, pair in best.items()}, grid, winner


def packet_rows(packets, counts, margins, variant, cap, by_case):
    groups = [("all", "all")]
    if by_case:
        groups.extend(("layout", site) for site in sorted({r["layout"] for r in packets}))
        groups.extend(("scenario", case) for case in dict.fromkeys(r["scenario"] for r in packets))
    for kind, group in groups:
        for name, margin in margins.items():
            ps = [p for p in packets if p["method"] == name and (kind == "all" or p[kind] == group)]
            cs = [c for c in counts if c["method"] == name and (kind == "all" or c[kind] == group)]
            yield dict(variant=variant, cap=cap, group_type=kind, group=group, method=name,
                       margin=margin, **validate.group_report(ps, cs))
