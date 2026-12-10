"""Compute 5 MHz tile-noise limits for both links at each supported compact-junction pose."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
from statistics import median

from .geometry import CASES, SITE
from .study_optics import paths, poses_at
from .study_traffic import write_rows
from sumo_poc import optical_rays as rays
from sumo_poc.optical_matched_aperture import (
    GAIN, TILE_NOISE_W, GUARD_DB, PRIMARY_TARGET, nlos,
)
from sumo_poc.optical_measurements import LampTable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    args = parser.parse_args()
    with (args.study/"traffic_index.csv").open(encoding="utf-8", newline="") as stream:
        tasks = [row for row in csv.DictReader(stream) if row["split"] == "test"]
    out = args.study/"optics"
    model = rays.RayModel(LampTable(), 4096)
    threshold = rays.target_snr(PRIMARY_TARGET, model.config, GUARD_DB)

    def score(task):
        rows = []
        for time, cars in poses_at(args.study, task["fcd"]):
            g = rays.Geometry(*(cars[key] for key in ("tx", "r", "t")), SITE, tuple(cars.values()))
            if not nlos(g, model.config):
                continue
            outside, branches = paths(model, g)
            if outside or any(branch.signal[-1] <= 0.0 for branch in branches):
                continue
            for correlation in (0.0, 0.01):
                launch = rays.TX_AXIS_W_SR
                limit = rays.joint_noise_limit(branches, GAIN, threshold, launch, correlation)
                passes = rays.joint_launch(branches, GAIN, threshold, TILE_NOISE_W, correlation) <= launch
                assert passes == (limit >= TILE_NOISE_W)
                rows.append(dict(seed=task["seed"], case=task["case"], time_s=time,
                                 pairwise_noise_correlation=correlation, tile_noise_limit_w_rms=limit,
                                 passes_at_0p1_uW=passes))
        return rows

    with ThreadPoolExecutor(max_workers=3) as workers:
        limits = [row for rows in workers.map(score, tasks) for row in rows]
    by_case = []
    for case in CASES:
        for correlation in (0.0, 0.01):
            group = [row for row in limits if row["case"]==case and row["pairwise_noise_correlation"]==correlation]
            passed = [row for row in group if row["passes_at_0p1_uW"]]
            ceilings = [row["tile_noise_limit_w_rms"] for row in group]
            by_case.append(dict(case=case, pairwise_noise_correlation=correlation, supported_ticks=len(group),
                                passing_ticks=len(passed), passing_runs=len({row["seed"] for row in passed}),
                                median_limit_w_rms=median(ceilings), max_limit_w_rms=max(ceilings)))
    write_rows(out/"noise_limits_by_pose.csv", limits)
    write_rows(out/"noise_limits_summary.csv", by_case)
    print("Saved independent and correlated noise limits.", flush=True)


if __name__ == "__main__":
    main()
