"""Score matched aperture, operating windows, blockage and noise at the compact corner."""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
from dataclasses import asdict
import json
from math import isclose
from pathlib import Path
from statistics import median

import numpy as np

from .geometry import CASES, DEPART, SITE, read_trajectory
from .study_traffic import NORTH_GREEN_END, write_rows
from sumo_poc import optical_rays as rays
from sumo_poc.optical_matched_aperture import (
    BEAM, BUDGETS, GAIN, TILE_NOISE_W, explain_geometry, GUARD_DB, PRIMARY_TARGET, nlos,
)
from sumo_poc.optical_measurements import LampTable, PERCENTILES


SENSITIVITY = {
    "nominal": (1.0, TILE_NOISE_W, 1.0),
    "lamp_20pct_lower": (0.8, TILE_NOISE_W, 1.0),
    "tile_noise_1uW_RMS": (1.0, 1e-6, 1.0),
    "receiver_noise_RMS_x2": (1.0, TILE_NOISE_W, 2.0),
}


def paths(model, geometry):
    inputs, outputs, _, outside = model.paths_for_profiles(geometry, BEAM, PERCENTILES)
    prefixes = []
    for k in range(2):
        outbound = outputs[k][k::2]
        signal = np.min(np.cumsum(inputs[:, k::2] * outbound, axis=1), axis=0)
        prefixes.append(rays.Branch(signal, np.cumsum(outbound**2), np.cumsum(outbound)))
    return outside, prefixes


def required(branch, threshold, gain, noise, receiver_rms_scale=1.0):
    if branch.signal[-1] <= 0.0:
        return None
    return float(np.min(rays.launch_at_threshold(branch, gain, threshold*receiver_rms_scale**2,
                                                noise/receiver_rms_scale)))


def score(models, seed, case, time, cars):
    g = rays.Geometry(*(cars[name] for name in ("tx", "r", "t")), SITE, tuple(cars.values()))
    eligible = nlos(g, models[0].config)
    row = dict(seed=seed, case=case, time_s=time, both_direct_paths_blocked=eligible,
               bus_present="bus" in cars, **explain_geometry(models,g))
    threshold = rays.target_snr(PRIMARY_TARGET, models[0].config, GUARD_DB)
    for model in models:
        suffix=model.budget
        outside, branches=paths(model,g) if eligible else (False,())
        active = [required(b,threshold,GAIN,TILE_NOISE_W) for b in branches] if not outside and eligible else [None]*2
        passive = [required(b,threshold,1,0.0) for b in branches] if not outside and eligible else [None]*2
        both = all(value is not None for value in active)
        status = ("direct_path_visible" if not eligible else "outside_source_grid" if outside else
                  "scored" if both else "no_joint_modeled_path")
        row.update({f"status_{suffix}":status,
                    f"active_a_{suffix}":active[0], f"active_b_{suffix}":active[1],
                    f"active_joint_{suffix}":max(active) if both else None,
                    f"passive_joint_{suffix}":max(passive) if both else None})
        for method, requirements in (("active",active),("passive",passive)):
            row[f"pass_{method}_{suffix}"] = both and max(requirements)<=rays.TX_AXIS_W_SR
        if suffix == max(BUDGETS):
            for name,(launch, noise, background) in SENSITIVITY.items():
                row[f"pass_{name}"] = both and all(required(b,threshold,GAIN,noise,background)
                                                  <= launch*rays.TX_AXIS_W_SR for b in branches)
    row["common_scored"] = all(row[f"status_{size}"]=="scored" for size in BUDGETS)
    return row


def poses_at(replay, fcd):
    return [(t,cars) for t,cars in read_trajectory(replay/fcd) if DEPART<=t<NORTH_GREEN_END]


def longest_span(times):
    best=0.0
    start=previous=None
    for time in times:
        if previous is None or not isclose(time-previous,.1,abs_tol=1e-7):
            start=time
        best=max(best,time-start)
        previous=time
    return round(best,4)


def summarize(rows):
    grouped=defaultdict(list)
    for row in rows:
        grouped[row["seed"],row["case"]].append(row)
    episodes=[]
    for (seed,case), group in grouped.items():
        eligible=sum(r["both_direct_paths_blocked"] for r in group)
        common=sum(r["common_scored"] for r in group)
        for size in BUDGETS:
            for method in ("active","passive"):
                all_pass = [r for r in group if r[f"pass_{method}_{size}"]]
                paired = [r for r in all_pass if r["common_scored"]]
                episodes.append(dict(seed=seed,case=case,tiles=size,mode=method,nlos=eligible,common=common,
                                     passes=len(all_pass),passes_common=len(paired),
                                     first_pass_s=min((r["time_s"] for r in all_pass),default=None),
                                     last_pass_s=max((r["time_s"] for r in all_pass),default=None),
                                     longest_joint_span_s=longest_span([r["time_s"] for r in all_pass])))
    summaries=[]
    for case in CASES:
        for size in BUDGETS:
            for method in ("active","passive"):
                group=[r for r in episodes if (r["case"],r["tiles"],r["mode"])==(case,size,method)]
                summaries.append(dict(case=case,tiles=size,mode=method,episodes=len(group),
                                      episodes_joint_pass=sum(r["passes"]>0 for r in group),
                                      nlos=sum(r["nlos"] for r in group),common=sum(r["common"] for r in group),
                                      passes=sum(r["passes"] for r in group),
                                      passes_common=sum(r["passes_common"] for r in group),
                                      median_longest_span_s=median(r["longest_joint_span_s"] for r in group),
                                      max_longest_span_s=max(r["longest_joint_span_s"] for r in group)))
    return episodes,summaries


def paired_bus(records, frames):
    rows=[]
    for seed in sorted({row["seed"] for row in records}):
        no={r["time_s"]:r for r in records if r["seed"]==seed and r["case"]=="turning"}
        yes={r["time_s"]:r for r in records if r["seed"]==seed and r["case"]=="bus"}
        matched, b_blocked, a_retained = 0,0,0
        blocked_time = None
        recovery_time = None
        changed_poses = 0
        for time in sorted(no.keys() & yes.keys()):
            a,b=frames[seed,"turning"][time],frames[seed,"bus"][time]
            if any(a[k]!=b[k] for k in ("tx","r","t")):
                changed_poses+=1
                continue
            matched+=1
            if not no[time]["pass_active_4096"]:
                continue
            added_blockage = (yes[time]["bus_present"] and yes[time]["status_4096"]=="no_joint_modeled_path"
                              and yes[time]["active_b_4096"] is None)
            if added_blockage:
                b_blocked+=1
                if blocked_time is None:
                    blocked_time=time
                if yes[time]["active_a_4096"] is not None and yes[time]["active_a_4096"]<=rays.TX_AXIS_W_SR:
                    a_retained+=1
            if blocked_time is not None and recovery_time is None and yes[time]["pass_active_4096"]:
                recovery_time=time
        rows.append(dict(seed=seed,matched_pose_ticks=matched,changed_pose_ticks=changed_poses,
                         bus_blocks_b_when_turn_passes=b_blocked,a_still_passes=a_retained,
                         first_b_blocked_s=blocked_time,first_joint_recovery_s=recovery_time))
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args=parser.parse_args()
    out=args.study/"optics"
    out.mkdir(exist_ok=False)
    with (args.study/"traffic_index.csv").open(encoding="utf-8",newline="") as stream:
        tasks=[r for r in csv.DictReader(stream) if r["split"]=="test"]
    table=LampTable()
    models=tuple(rays.RayModel(table,n) for n in BUDGETS)

    def run(task):
        seed,case=int(task["seed"]),task["case"]
        trajectory=poses_at(args.study,task["fcd"])
        return (seed,case),trajectory,[score(models,seed,case,t,cars) for t,cars in trajectory]

    with ThreadPoolExecutor(max_workers=3) as workers:
        outputs=list(workers.map(run,tasks))
    frames={key:dict(trajectory) for key,trajectory,_ in outputs}
    rows=[row for _,_,values in outputs for row in values]
    episodes,summaries=summarize(rows)
    paired=paired_bus(rows,frames)
    write_rows(out/"optical_timeseries.csv",rows)
    write_rows(out/"optical_by_seed.csv",episodes)
    write_rows(out/"optical_summary.csv",summaries)
    write_rows(out/"paired_bus.csv",paired)
    sensitivity=[]
    for case in CASES:
        valid=[r for r in rows if r["case"]==case and r["both_direct_paths_blocked"]]
        for name,(launch,noise,receiver) in SENSITIVITY.items():
            field=f"pass_{name}"
            sensitivity.append(dict(case=case,condition=name,available_w_sr_rms=launch*rays.TX_AXIS_W_SR,
                                    tile_noise_w_rms=noise,receiver_noise_rms_factor=receiver,nlos=len(valid),
                                    passing_ticks=sum(r[field] for r in valid),
                                    passing_seeds=len({r["seed"] for r in valid if r[field]})))
    write_rows(out/"sensitivity.csv",sensitivity)
    (out/"run.json").write_text(json.dumps(dict(site=asdict(SITE),bandwidth_mhz=models[0].config.bandwidth_mhz,
        beam=asdict(BEAM),headlamp_percentiles=PERCENTILES,tile_counts=BUDGETS,gain=GAIN,
        target_mbps_per_receiver=PRIMARY_TARGET,margin_db=GUARD_DB,launch_w_sr_rms=rays.TX_AXIS_W_SR,
        tile_noise_w_rms=TILE_NOISE_W,scoring_window_s=[DEPART,NORTH_GREEN_END],
        scope="Modeled per-tile feasibility. Longest span is elapsed time between sampled passing endpoints.",
        filters="Both direct routes blocked by the building. Common-scored means supported two-branch paths for both apertures.",
        ),indent=2)+"\n",encoding="utf-8")
    for row in summaries:
        print(row,flush=True)
    print("Matched blockage episodes:",sum(r["bus_blocks_b_when_turn_passes"]>0 for r in paired),
          "with recovery:",sum(r["first_joint_recovery_s"] is not None for r in paired),flush=True)


if __name__=="__main__":
    main()
