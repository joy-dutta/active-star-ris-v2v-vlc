"""Retest the normalized pilot-aided packet comparison on the compact SUMO corner."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np
import sklearn
from threadpoolctl import threadpool_limits

from .geometry import SITE
from .study_optics import poses_at
from .study_traffic import write_rows
from sumo_poc import residual_benchmark as benchmark, traffic, validate

LAYOUT = "compact_signalized_corner"
PILOT_TIMES = (.125, .25, .5, .75, 1.5, 3.0)
PRIMARY_METHODS = ("nominal", "pilot", "pilot_tuned", "physical_no_pilot", "physical")


@dataclass(frozen=True)
class AgeWeightedPilot:
    tau: float

    def predict(self, row, conservative=False):
        return math.exp(-row.pilot_age_s / self.tau) * row.pilot_log_ratio if row.pilot_valid else 0.0


def make_episodes(study, split, config):
    with (study/"traffic_index.csv").open(encoding="utf-8", newline="") as stream:
        records = [row for row in csv.DictReader(stream) if row["split"] == split]
    data, estimates = [], []
    for row in records:
        frames = []
        for time, cars in poses_at(study,row["fcd"]):
            converted = {key:traffic.Vehicle(p.x,p.y,math.radians(90-p.heading_deg),p.speed,p.length,p.width,p.height)
                         for key,p in cars.items()}
            frames.append(traffic.Frame(time, converted))
        episode = validate.collect(frames,LAYOUT,SITE,int(row["seed"]),row["case"],config)
        data.append(episode)
        estimates.append(validate.build_estimates(episode,benchmark.DELAY,benchmark.CADENCE,config))
    return data, estimates


def errors(models, data):
    features, y = benchmark.labelled(*data, eligible_only=True)
    usable_pilot = np.array([row.pilot_valid for row in features])
    rows = []
    for name, model in models.items():
        estimates = np.clip([model.predict(validate.features_for(row,name)) if model else 0.
                             for row in features], -8, 8)
        difference = (estimates-y)/validate.LOG10
        for trial, vector in (
            ("all",difference),("pilot_available",difference[usable_pilot]),
            ("pilot_unavailable",difference[~usable_pilot]),
        ):
            rows.append(dict(method=name,subset=trial,labels=len(vector),
                             rmse_db=float(np.sqrt(np.mean(vector**2))) if len(vector) else None,
                             mae_db=float(np.mean(np.abs(vector))) if len(vector) else None))
    return rows


def threshold_comparisons(packets, names, variant):
    return [dict(variant=variant,method=name,reference="physical",sampled_delivery=sampled,
                 **validate.paired_interval(packets,"physical",name,stochastic=sampled))
            for name in names if name!="physical" for sampled in (False,True)]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args=parser.parse_args()
    out=args.study/"controller_normalized"
    out.mkdir(exist_ok=False)
    config = validate.solver_config(64)
    with threadpool_limits(limits=1):
        train = make_episodes(args.study,"train",config)
        validation = make_episodes(args.study,"validation",config)
        models, fit_grid, history, train_count, val_count = benchmark.fit_models(train,validation)
        print("Tuning margins on the reserved validation runs.",flush=True)
        baseline_choices = {f"pilot_tau_{value:g}": AgeWeightedPilot(value) for value in PILOT_TIMES}
        val_models = benchmark.cache_models(models | baseline_choices, validation[1])
        margins, grid, _ = benchmark.tune_packets(validation,val_models,config)
        selection = max((row for row in grid if row["method"] in baseline_choices),
                        key=lambda row:(row["joint_expected"],-row["mean_panel_cost"]))
        picked = selection["method"]
        models["pilot_tuned"] = baseline_choices[picked]
        operating = {method:margins[method] for method in models if method!="pilot_tuned"}
        operating["pilot_tuned"] = margins[picked]
        fitted_winner = max(
            (row for row in grid if row["method"] in set(models)-set(PRIMARY_METHODS)),
            key=lambda row:(row["joint_expected"],-row["mean_panel_cost"]))["method"]
        del train,val_models
        print(f"Validation selected pilot tau {models['pilot_tuned'].tau:g} s. Building held-out predictions.",flush=True)
        test = make_episodes(args.study,"test",config)
        cached = benchmark.cache_models(models,test[1])
        error_rows=errors(cached,test)
        summary,intervals = [],[]
        for variant, cap in (
            ("validation_selected", benchmark.CAP), ("zero_guardband",benchmark.CAP),
            ("lower_cap",.65), ("higher_cap",.85),
        ):
            settings=(dict.fromkeys(operating,0.0) if variant=="zero_guardband" else operating) | {"oracle":0.}
            packets,counts=benchmark.packet_score(*test,cached,settings,config,cap)
            summary.extend(benchmark.packet_rows(packets,counts,settings,variant,cap,True))
            intervals.extend(threshold_comparisons(packets,operating,variant))
            if variant=="validation_selected":
                write_rows(out/"heldout_packets.csv",packets)
                write_rows(out/"heldout_packet_counters.csv",counts)
            print("Completed compact packet replay",variant,flush=True)
        write_rows(out/"heldout_packet_summary.csv",summary)
        write_rows(out/"paired_ridge_advantage.csv",intervals)
        write_rows(out/"heldout_calibration_error.csv",error_rows)
        write_rows(out/"validation_packet_operating_points.csv",grid)
        write_rows(out/"fit_candidates.csv",fit_grid)
        write_rows(out/"dnn_training_history.csv",history)
        metadata=dict(
            scope="Normalized synthetic channel and IM/DD OOK packet experiment at the pictured signalized corner. "
                  "Test seeds hold out approach timing, speeds and simulated devices and conditions on this site.",
            numbers=dict(train_episodes=96,validation_episodes=len(validation[0]),test_episodes=len(test[0]),
                         labelled_train_links=train_count,labelled_validation_links=val_count),
            numpy=np.__version__,sklearn=sklearn.__version__,model_seed=benchmark.SEED,
            pilot_period_s=benchmark.CADENCE*validate.DT,actuation_delay_s=benchmark.DELAY*validate.DT,
            deadline_s=validate.DEADLINE,panel_budget_normalized=config.max_elements,cost_cap=benchmark.CAP,
            primary_comparison="physical (pilot-fed ridge) versus pilot and validation-tuned pilot under the same exact allocator",
            primary_margins=operating,tuned_pilot_tau_s=models["pilot_tuned"].tau,
            best_nonlinear_by_validation=fitted_winner,
        )
        (out/"run.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
        for row in summary:
            if row["variant"]=="validation_selected" and row["group_type"]=="all":
                print(row["method"],row["packets"], f"{row['joint_expected']:.6f}",f"{row['mean_panel_cost']:.6f}",flush=True)


if __name__=="__main__":
    main()
