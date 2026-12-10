"""Check mounting sensitivity and exact tile-count/gain choices on the held-out traces."""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
from dataclasses import replace
from math import cos, radians, sin
from pathlib import Path
from statistics import median

from .geometry import CASES, SITE
from .study_optics import longest_span, paths, poses_at, required
from .study_traffic import write_rows
from sumo_poc import optical_rays as rays, optics
from sumo_poc.optical_matched_aperture import (
    GAIN, TILE_NOISE_W, GUARD_DB, PRIMARY_TARGET, nlos,
)
from sumo_poc.optical_measurements import LampTable

MOUNTS=(
    ("reference",.45,0.0), ("height_0p55",.55,0.0), ("height_0p75",.75,0.0),
    ("yaw_minus_3deg",.45,-3.0), ("yaw_plus_3deg",.45,3.0),
)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args=parser.parse_args()
    out=args.study/"mount_and_allocation"
    out.mkdir(exist_ok=False)
    with (args.study/"traffic_index.csv").open(encoding="utf-8",newline="") as f:
        tasks=[r for r in csv.DictReader(f) if r["split"]=="test"]
    model=rays.RayModel(LampTable(),4096)
    threshold=rays.target_snr(PRIMARY_TARGET,model.config,GUARD_DB)
    launch=rays.TX_AXIS_W_SR
    sites=[]
    nx,ny=SITE.normal
    for label,height,yaw in MOUNTS:
        rotation=radians(yaw)
        normal=(nx*cos(rotation)-ny*sin(rotation),nx*sin(rotation)+ny*cos(rotation))
        sites.append((label,height,yaw,replace(SITE,panel_xyz=(*SITE.panel_xyz[:2],height),normal_xy=normal)))

    def run(task):
        seed,case=int(task["seed"]),task["case"]
        trajectory=poses_at(args.study,task["fcd"])
        results,choices=[],[]
        for time,cars in trajectory:
            geometry=rays.Geometry(*(cars[k] for k in ("tx","r","t")),SITE,tuple(cars.values()))
            if not nlos(geometry,model.config):
                continue
            for label,height,yaw,site in sites:
                outside,branches=paths(model,replace(geometry,scene=site))
                available=not outside and all(branch.signal[-1]>0. for branch in branches)
                passes=available and all(required(b,threshold,GAIN,TILE_NOISE_W)<=launch for b in branches)
                results.append(dict(seed=seed,case=case,time_s=time,mount=label,panel_height_m=height,
                                    yaw_offset_deg=yaw,measured_angle_support=not outside,
                                    both_modeled_paths=available,joint_pass=passes))
                if label=="reference" and passes:
                    exact=rays.explicit_action(branches,model.config,threshold,launch,TILE_NOISE_W,
                                               gains=range(1,GAIN+1))
                    fixed=rays.explicit_action(branches,model.config,threshold,launch,TILE_NOISE_W,gains=(GAIN,))
                    assert exact is not None and fixed is not None
                    for action in (exact,fixed):
                        assert min(rays.snr_pair(branches,action,launch,TILE_NOISE_W))>=threshold*(1.-1e-12)
                    cost,fixed_cost=optics.action_cost(exact,model.config),optics.action_cost(fixed,model.config)
                    assert cost<=fixed_cost+1e-12
                    choices.append(dict(seed=seed,case=case,time_s=time,m_r=exact.m_r,m_t=exact.m_t,
                                        gain_r=exact.beta_r,gain_t=exact.beta_t,
                                        normalized_exact_cost=cost,normalized_fixed_max_gain_cost=fixed_cost))
        return results,choices

    with ThreadPoolExecutor(max_workers=3) as workers:
        runs=list(workers.map(run,tasks))
    results=[r for values,_ in runs for r in values]
    allocations=[r for _,values in runs for r in values]
    summary=[]
    for case in CASES:
        for label,*_ in MOUNTS:
            group=[r for r in results if r["case"]==case and r["mount"]==label]
            times=defaultdict(list,{int(r["seed"]):[] for r in group})
            for r in group:
                if r["joint_pass"]:
                    times[r["seed"]].append(r["time_s"])
            summary.append(dict(case=case,mount=label,nlos=len(group),
                                supported=sum(r["both_modeled_paths"] for r in group),
                                passes=sum(len(values) for values in times.values()),
                                runs_with_pass=sum(bool(values) for values in times.values()),
                                median_longest_span_s=median(longest_span(values) for values in times.values())))
    write_rows(out/"mount_timeseries.csv",results)
    write_rows(out/"mount_summary.csv",summary)
    write_rows(out/"allocation_choices.csv",allocations)
    print("Exact per-tile allocator checked",len(allocations),"feasible poses.",flush=True)
    for r in summary:
        print(r,flush=True)


if __name__=="__main__":
    main()
