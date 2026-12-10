"""Check the fourth case against the 5 MHz, absolute per-tile optical model."""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
from math import sqrt
from pathlib import Path
from statistics import median

from .glare_replay import EXPOSURES, LAYOUT, SITE, glare, sun_for
from .study_optics import longest_span, paths, poses_at, required
from .study_traffic import write_rows
from sumo_poc import optical_rays as rays, validate
from sumo_poc.optical_matched_aperture import (
    GAIN, TILE_NOISE_W, explain_geometry, GUARD_DB, PRIMARY_TARGET, nlos,
)
from sumo_poc.optical_measurements import LampTable
from sumo_poc.validation_optics import make_profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args = parser.parse_args()
    out = args.study/"optics"
    out.mkdir(exist_ok=False)
    with (args.study/"traffic_index.csv").open(encoding="utf-8",newline="") as stream:
        tasks = [row for row in csv.DictReader(stream) if row["split"]=="test"]
    models = tuple(rays.RayModel(LampTable(),size) for size in (1024,4096))
    config = models[-1].config
    threshold = rays.target_snr(PRIMARY_TARGET,config,GUARD_DB)

    def score(task):
        seed = int(task["seed"])
        ambient = validate.choose_env(validate.seeded("environment",LAYOUT,seed)).ambient
        sun, profile = sun_for(seed), make_profile(LAYOUT,seed)
        output = []
        for time,cars in poses_at(args.study,task["fcd"]):
            geometry = rays.Geometry(*(cars[k] for k in ("tx","r","t")),SITE,tuple(cars.values()))
            visible, loads = zip(*(glare(pose,sun,profile,ambient,config) for pose in geometry.targets))
            both_blocked = nlos(geometry,config)
            details = explain_geometry(models,geometry)
            data = {name:[] for name in EXPOSURES}
            for model in models:
                outside, branches = paths(model,geometry) if both_blocked else (False,())
                supported = bool(branches) and not outside and all(b.signal[-1]>0 for b in branches)
                for name,scale in EXPOSURES.items():
                    for mode,gain,tile_noise in (("active",GAIN,TILE_NOISE_W),("passive",1,0.)):
                        needs = [required(branch,threshold,gain,tile_noise,sqrt(1+load*scale))
                                 for branch,load in zip(branches,loads,strict=True)] if supported else [None,None]
                        passing = supported and max(needs)<=rays.TX_AXIS_W_SR
                        data[name].append(dict(tiles=model.budget,mode=mode,supported=supported,
                                               required_a=needs[0],required_b=needs[1],pass_both=passing))
            for name,scale in EXPOSURES.items():
                for result in data[name]:
                    output.append(dict(seed=seed,time_s=time,exposure=name,nlos=both_blocked,
                                       A_solar_visibility=visible[0], B_solar_visibility=visible[1],
                                       A_solar_noise_variance_ratio=1+scale*loads[0],B_solar_noise_variance_ratio=1+scale*loads[1],
                                       **result,C_to_panel_m=details["tx_hop_m"],panel_to_A_m=details["r_hop_m"],
                                       panel_to_B_m=details["t_hop_m"]))
        return output

    with ThreadPoolExecutor(max_workers=3) as pool:
        rows = [row for group in pool.map(score,tasks) for row in group]
    groups = defaultdict(list)
    for row in rows:
        groups[row["exposure"],row["tiles"],row["mode"]].append(row)
    summary = []
    for (exposure,size,mode),group in groups.items():
        runs = {row["seed"]:[] for row in group}
        for row in group:
            if row["pass_both"]:
                runs[row["seed"]].append(row["time_s"])
        summary.append(dict(exposure=exposure,tiles=size,mode=mode,runs=len(runs),
                            joint_pass_runs=sum(bool(times) for times in runs.values()),
                            nlos_ticks=sum(row["nlos"] for row in group),
                            supported_ticks=sum(row["supported"] for row in group),
                            joint_pass_ticks=sum(map(len,runs.values())),
                            median_span_s=median(longest_span(times) for times in runs.values()),
                            max_B_receiver_variance_ratio=max(row["B_solar_noise_variance_ratio"] for row in group if row["nlos"])))
    write_rows(out/"glare_optical_timeseries.csv",rows)
    write_rows(out/"glare_optical_summary.csv",summary)
    print("Saved 5 MHz checks for all 64 test drives and four illumination levels.",flush=True)


if __name__=="__main__":
    main()
