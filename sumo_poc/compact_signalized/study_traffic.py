"""Generate paired SUMO replays for the approved compact, signalized corner."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from dataclasses import asdict
from pathlib import Path
import random
import subprocess
import sys

from .geometry import (
    CASES, DEPART, MOTION, NORTH_GREEN_END, SITE, VEHICLES,
    find_sumo, prepare_network, run_case, seeds_for,
)


SPLITS = seeds_for("motion_seeds")
BUS_SPEED = MOTION["bus_speed_m_s"]


def write_rows(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=tuple(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def setup(seed, north_end):
    rng = random.Random(seed)
    return {
        "speed": rng.uniform(*MOTION["approach_speed_m_s"]),
        "positions": {
            "tx": rng.uniform(*MOTION["C_initial_x_m"]),
            "r": rng.uniform(*MOTION["A_initial_y_m"]),
            "t": north_end + MOTION["B_offset_to_lane_end_m"] + rng.uniform(*MOTION["B_jitter_m"]),
            "bus": BUS_SPEED * MOTION["bus_reference_seconds"] - VEHICLES["bus"][0]
                   + rng.uniform(*MOTION["bus_jitter_m"]),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--sumo-bin", type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(exist_ok=False)
    binary = find_sumo(args.sumo_bin)
    network_dir = out / "network"
    net = prepare_network(network_dir)
    lane = next(row for row in net.iter("lane") if row.get("id") == "N_in_1")
    north_end = float(lane.attrib["shape"].split()[-1].split(",")[1])
    seed_settings = {seed: setup(seed, north_end) for group in SPLITS.values() for seed in group}
    manifest = {
        "network": "Compact signalized two-way corner shown in the review figures",
        "sumo_version": subprocess.check_output([binary, "--version"], text=True).splitlines()[0],
        "python": sys.version.split()[0],
        "scene": asdict(SITE), "vehicle_dimensions_m": VEHICLES,
        "splits": {name: list(seeds) for name, seeds in SPLITS.items()},
        "traffic_cases": CASES, "car_departure_s": DEPART, "capture_s": MOTION["bus_reference_seconds"],
        "study_interval_s": [DEPART, NORTH_GREEN_END],
        "bus_speed_m_s": BUS_SPEED,
        "seed_settings": seed_settings,
        "pairing": "Same approach start points, speed, signal timing and seed for all three cases. "
                   "B goes straight or turns left. The bus travels straight in A's lane ahead of A.",
    }
    (out/"traffic_manifest.json").write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")

    def run(job):
        split, seed, case = job
        settings = seed_settings[seed]
        target = out / "traffic" / str(seed) / case
        frames = run_case(target, network_dir, net, binary, case,
                          launch_positions=settings["positions"], speed=settings["speed"],
                          seed=seed)
        assert frames[0][0] == DEPART, (seed, case, frames[0][0])
        assert frames[-1][0] >= NORTH_GREEN_END
        return dict(split=split, seed=seed, case=case, fcd=(target/"trajectory.fcd.xml").relative_to(out).as_posix(),
                    snapshots=len(frames), first_time_s=frames[0][0], last_time_s=frames[-1][0])

    jobs = [(split, seed, case) for split, seeds in SPLITS.items() for seed in seeds for case in CASES]
    with ThreadPoolExecutor(max_workers=6) as pool:
        rows = list(pool.map(run, jobs))
    write_rows(out/"traffic_index.csv", rows)
    print(f"Completed {len(rows)} SUMO traces with {len(seed_settings)} independent arrival seeds.", flush=True)


if __name__ == "__main__":
    main()
