"""Generate new B-turn drives and model directional sunlight at the receivers."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
import json
import math
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

from .geometry import (
    DEPART, NORTH_GREEN_END, SETUP, SITE, VEHICLES,
    find_sumo, prepare_network, run_case, seeds_for,
)
from .study_traffic import setup, write_rows
from sumo_poc import optics, validate
from sumo_poc.validation_optics import _detector_acceptance


LAYOUT = "compact_signalized_sunlight"
SEEDS = seeds_for("daylight_seeds")
CONFIRMATION_SEEDS = seeds_for("confirmation_seeds")
SUN = SETUP["sun"]
EXPOSURES = SUN["exposure_scale"]


@dataclass(frozen=True)
class Sun:
    azimuth_deg: float
    elevation_deg: float
    added_variance_per_ambient: float
    estimated_azimuth_deg: float
    estimated_elevation_deg: float


def sun_for(seed):
    rng = validate.seeded("glare_protocol_v1", seed)
    azimuth = rng.uniform(*SUN["azimuth_deg"])
    elevation = rng.uniform(*SUN["elevation_deg"])
    strength = rng.uniform(*SUN["added_variance_per_ambient"])
    return Sun(azimuth, elevation, strength, azimuth+rng.uniform(*SUN["azimuth_error_deg"]),
               elevation+rng.uniform(*SUN["elevation_error_deg"]))


@lru_cache(maxsize=2048)
def ray_offsets(azimuth, elevation):
    offsets = ((0.,0.),(-.25,0.),(.25,0.),(0.,-.25),(0.,.25))
    rays = []
    for da,de in offsets:
        a,e = math.radians(azimuth+da), math.radians(elevation+de)
        rays.append((1000*math.sin(a)*math.cos(e), 1000*math.cos(a)*math.cos(e), 1000*math.sin(e)))
    return rays


def glare(pose, sun, receiver, ambient, config, *, estimated=False):
    if estimated:
        azimuth, elevation = sun.estimated_azimuth_deg, sun.estimated_elevation_deg
        receiver = replace(receiver,detector_horizontal_deg=76.,detector_vertical_deg=35.)
        strength = 2.
    else:
        azimuth, elevation = sun.azimuth_deg, sun.elevation_deg
        strength = sun.added_variance_per_ambient
    point = (pose.x, pose.y, config.receiver_height_m)
    open_fraction = sum(optics._clear(point,tuple(a+b for a,b in zip(point,offset,strict=True)),SITE.buildings,())
                        for offset in ray_offsets(azimuth,elevation))/5
    yaw = (azimuth-pose.heading_deg+180)%360-180
    acceptance = _detector_acceptance(yaw,elevation,receiver)
    return open_fraction,open_fraction*acceptance*ambient*strength


def added_receiver_noise(pair, loads):
    return optics.LinkPair(*(replace(link,d=link.d*(1+load)) for link,load in zip((pair.r,pair.t),loads,strict=True)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--confirm",action="store_true")
    parser.add_argument("--sumo-bin",type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(exist_ok=False)
    binary = find_sumo(args.sumo_bin)
    net_dir = out/"network"
    net = prepare_network(net_dir)
    lane = next(row for row in net.iter("lane") if row.get("id")=="N_in_1")
    north_end = float(lane.attrib["shape"].split()[-1].split(",")[1])
    groups = CONFIRMATION_SEEDS if args.confirm else SEEDS
    settings = {seed:setup(seed,north_end) for seeds in groups.values() for seed in seeds}

    def run(job):
        split,seed = job
        target = out/"traffic"/str(seed)/"turning"
        sampler = settings[seed]
        frames = run_case(target,net_dir,net,binary,"turning",launch_positions=sampler["positions"],
                          speed=sampler["speed"],seed=seed)
        fcd = target/"trajectory.fcd.xml"
        assert len([t for t,_ in frames if DEPART<=t<NORTH_GREEN_END])==75
        assert not (target/"sumo.log").read_text(encoding="utf-8").strip()
        exits = {(car.get("id"),car.get("lane")) for car in ET.parse(fcd).iter("vehicle")}
        assert {("tx","E_out_0"),("r","S_out_0"),("t","E_out_0")} <= exits
        return dict(split=split,seed=seed,case="turning",fcd=fcd.relative_to(out).as_posix(),
                    speed_m_s=sampler["speed"],**asdict(sun_for(seed)))

    jobs = [(split,seed) for split,seeds in groups.items() for seed in seeds]
    with ThreadPoolExecutor(max_workers=6) as pool:
        rows = list(pool.map(run,jobs))
    assert len({row["seed"] for row in rows})==len(rows)
    write_rows(out/"traffic_index.csv",rows)
    manifest = dict(sumo_version=subprocess.check_output([binary,"--version"],text=True).splitlines()[0],
                    scene=asdict(SITE),vehicles=VEHICLES,route="B turns left, A goes straight, C on the west approach",
                    splits={name:list(seeds) for name,seeds in groups.items()},
                    scoring_window_s=[DEPART,NORTH_GREEN_END],exposures=EXPOSURES)
    (out/"traffic_manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    print(f"Generated {len(rows)} checked SUMO drives.",flush=True)


if __name__=="__main__":
    main()
