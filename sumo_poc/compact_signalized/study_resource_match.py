"""Check whether the link correction keeps an advantage within shared cost budgets."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

from threadpoolctl import threadpool_limits

from .study_controller import AgeWeightedPilot, make_episodes
from .study_traffic import write_rows
from sumo_poc import residual_benchmark as benchmark, validate


METHODS = ("pilot", "pilot_tuned", "physical_no_pilot", "physical")
MARGINS = tuple(sorted(set(validate.MARGINS) | {
    -2.0, -1.8, -1.6, -1.4, -1.3, -1.25, -1.15, -1.10, -1.05, -1.0,
    -.9, -.825, -.675, -.6, -.525, -.375, -.325,
}))


def reports(data, models, margins, config):
    packets, counts = benchmark.packet_score(*data, models, margins, config, benchmark.CAP)
    summary = [dict(method=name, margin=margin,
                    **validate.group_report([row for row in packets if row["method"] == name],
                                            [row for row in counts if row["method"] == name]))
               for name, margin in margins.items()]
    return summary, packets, counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    args = parser.parse_args()
    earlier = json.loads((args.study/"controller_normalized/run.json").read_text(encoding="utf-8"))
    out = args.study/"controller_cost_matched"
    out.mkdir(exist_ok=False)
    config = validate.solver_config(64)
    with threadpool_limits(limits=1):
        fitted = validate.fitted(make_episodes(args.study, "train", config)[1])
        models = {name: fitted[name] for name in METHODS if name in fitted}
        models["pilot_tuned"] = AgeWeightedPilot(earlier["tuned_pilot_tau_s"])
        validation = make_episodes(args.study, "validation", config)
        cached = benchmark.cache_models(models, validation[1])
        grid = []
        for margin in MARGINS:
            rows, _, _ = reports(validation, cached, dict.fromkeys(METHODS, margin), config)
            grid.extend(rows)
        write_rows(out/"validation_cost_grid.csv", grid)
        anchored = {row["method"]: row["mean_panel_cost"] for row in grid
                    if row["margin"] == earlier["primary_margins"][row["method"]]}
        chosen = []
        for anchor in ("pilot", "pilot_tuned", "physical"):
            budget = anchored[anchor]
            for name in METHODS:
                eligible = [row for row in grid if row["method"]==name and row["mean_panel_cost"]<=budget+1e-12]
                best = max(eligible, key=lambda row: (row["joint_expected"], -row["mean_panel_cost"]))
                chosen.append(dict(budget_anchor=anchor, validation_budget=budget, **best))
        write_rows(out/"validation_selections.csv", chosen)
        print("Validation selected operating points for three average-cost ceilings.", flush=True)

        test = make_episodes(args.study, "test", config)
        cached = benchmark.cache_models(models, test[1])
        points = defaultdict(dict)
        for row in chosen:
            points[row["budget_anchor"]][row["method"]] = row["margin"]
        all_rows, all_packets, all_counts, intervals = [], [], [], []
        for anchor, choices in points.items():
            rows, packets, counts = reports(test, cached, choices, config)
            all_rows.extend(dict(budget_anchor=anchor, **row) for row in rows)
            all_packets.extend(dict(budget_anchor=anchor, **row) for row in packets)
            all_counts.extend(dict(budget_anchor=anchor, **row) for row in counts)
            cost = {row["method"]: row["mean_panel_cost"] for row in rows}
            for name in ("pilot", "pilot_tuned", "physical_no_pilot"):
                for sampled in (False, True):
                    intervals.append(dict(budget_anchor=anchor, reference=name, sampled_delivery=sampled,
                                          ridge_minus_reference_mean_cost=cost["physical"]-cost[name],
                                          **validate.paired_interval(packets, "physical", name, stochastic=sampled)))
        write_rows(out/"heldout_summary.csv", all_rows)
        write_rows(out/"heldout_paired_differences.csv", intervals)
        write_rows(out/"heldout_packets.csv", all_packets)
        write_rows(out/"heldout_counters.csv", all_counts)
        print("Finished held-out resource comparisons.", flush=True)


if __name__ == "__main__":
    main()
