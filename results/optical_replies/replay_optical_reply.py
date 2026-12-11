"""Test sequential optical warning and reply on the archived Fig. 6 drives."""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
from hashlib import file_digest
from io import TextIOWrapper
import json
from pathlib import Path
from statistics import median
import sys
from zipfile import ZipFile

import numpy as np

RELEASE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(RELEASE))

from sumo_poc import optical_rays as rays, optics
from sumo_poc.compact_signalized import study_optics as study
from sumo_poc.compact_signalized.study_traffic import write_rows
from sumo_poc.optical_measurements import PERCENTILES


TRAFFIC = RELEASE / "data/signalized_corner/replay_inputs.zip"
DIRECTIONS = Path(__file__).resolve().parent / "directions/per_pose.csv"
VEHICLE = {"C": "tx", "A": "r", "B": "t"}
TILES = 4096
RATE_BPS = int(study.PRIMARY_TARGET * 1_000_000)
WARNING_BYTES = 256
REPLY_BYTES = 32
SWITCH_US = 300_000
SAMPLE_US = 100_000
WARNING_US = WARNING_BYTES * 8 * 1_000_000 // RATE_BPS
REPLY_US = REPLY_BYTES * 8 * 1_000_000 // RATE_BPS
REPLY_START_US = WARNING_US + SWITCH_US
TOTAL_US = REPLY_START_US + REPLY_US


def load_drives():
    drives = {}
    with ZipFile(TRAFFIC) as archive:
        with archive.open("motion/traffic_index.csv") as raw, TextIOWrapper(raw, encoding="utf-8") as stream:
            tasks = [row for row in csv.DictReader(stream) if row["split"] == "test"]
        for row in tasks:
            with archive.open("motion/" + row["fcd"]) as stream:
                frames = study.read_trajectory(stream)
            key = int(row["seed"]), row["case"]
            drives[key] = {round(time * 1_000_000): cars for time, cars in frames
                           if study.DEPART <= time < study.NORTH_GREEN_END}
    if len(drives) != 96 or sum(map(len, drives.values())) != 7200:
        raise ValueError("Expected the 96 held-out drives and 7,200 poses used for Fig. 6.")
    return drives


def saved_direction_checks(path=DIRECTIONS):
    saved = {}
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if "C" not in (row["sender"], row["receiver"]):
                continue
            key = (int(row["seed"]), row["case"], round(float(row["time_s"]) * 1_000_000),
                   row["sender"], row["receiver"])
            saved[key] = row
    return saved


def link_at_pose(model, cars, sender, receiver, threshold):
    source = cars[VEHICLE[sender]]
    target = cars[VEHICLE[receiver]]
    site = study.SITE
    blocked = not optics.direct_clear(source, target, (), site, config=model.config)
    if not blocked:
        return {"blocked": False, "in_grid": False, "mode": "", "pass": False}
    nx, ny = site.normal
    x, y, _ = site.panel_xyz
    source_side = (source.x - x) * nx + (source.y - y) * ny
    target_side = (target.x - x) * nx + (target.y - y) * ny
    branch = 0 if source_side * target_side > 0 else 1
    geometry = rays.Geometry(source, target, target, site, tuple(cars.values()))
    incident, transfers, illuminated, outside = model.paths_for_profiles(
        geometry, study.BEAM, PERCENTILES
    )
    in_grid = illuminated and not outside
    passed = False
    if in_grid:
        outgoing = transfers[branch]
        full = rays.Branch(np.array([np.min(incident @ outgoing)]),
                           np.array([outgoing @ outgoing]), np.array([outgoing.sum()]))
        required = rays.launch_at_threshold(full, study.GAIN, threshold, study.TILE_NOISE_W)[0]
        passed = bool(required <= rays.TX_AXIS_W_SR)
    return {"blocked": blocked, "in_grid": in_grid, "mode": "R" if branch == 0 else "T",
            "pass": passed}


def sample_times(start, stop):
    lower = start // SAMPLE_US * SAMPLE_US
    upper = (stop + SAMPLE_US - 1) // SAMPLE_US * SAMPLE_US
    return range(lower, upper + 1, SAMPLE_US)


def packet_pass(times, readings, direction):
    supports = [readings[time, direction] for time in times]
    return all(row["pass"] for row in supports) and len({row["mode"] for row in supports}) == 1


def run_drive(key, poses, model, threshold, saved):
    seed, case = key
    output, diagnostics = [], []
    for peer in ("A", "B"):
        directions = (("C", peer), (peer, "C"))
        eligible_reverse = [saved[seed, case, time, peer, "C"] for time in poses
                            if saved[seed, case, time, peer, "C"]["building_blocks_direct"] == "True"]
        covered_reverse = sum(row["source_panel_supported"] == "True"
                              and row["outside_beam_grid"] == "False"
                              for row in eligible_reverse)
        diagnostics.append(dict(seed=seed, case=case, peer=peer,
                                reverse_nlos_poses=len(eligible_reverse),
                                reverse_in_grid_poses=covered_reverse))
        if not covered_reverse:
            continue
        readings = {}
        for time, cars in poses.items():
            for direction in directions:
                row = link_at_pose(model, cars, *direction, threshold)
                reference = saved[seed, case, time, *direction]
                if row["blocked"] != (reference["building_blocks_direct"] == "True"):
                    raise ValueError(f"Direct path status differs from the saved replay at {key}, {time}.")
                if row["blocked"]:
                    in_grid = (reference["source_panel_supported"] == "True"
                               and reference["outside_beam_grid"] == "False")
                    if row["in_grid"] != in_grid or (row["pass"] and reference["full_pass"] != "True"):
                        raise ValueError(f"Link disagrees with the saved replay at {key}, {time}, {direction}.")
                readings[time, direction] = row

        for time in poses:
            warning_times = sample_times(time, time + WARNING_US)
            reply_times = sample_times(time + REPLY_START_US, time + TOTAL_US)
            if not all(t in poses for t in (*warning_times, *reply_times)):
                continue
            if not all(readings[time, direction]["blocked"] for direction in directions):
                continue
            warning = packet_pass(warning_times, readings, directions[0])
            reply = warning and packet_pass(reply_times, readings, directions[1])
            output.append(dict(seed=seed, case=case, peer=peer, start_s=time / 1_000_000,
                               warning_pass=warning, exchange_pass=reply,
                               elapsed_ms=TOTAL_US / 1000 if reply else None))
    return output, diagnostics


def summarize(attempts):
    groups = defaultdict(list)
    for row in attempts:
        groups[row["peer"], row["case"], row["seed"]].append(row)
    by_drive = []
    for (peer, case, seed), rows in sorted(groups.items()):
        passed = [row for row in rows if row["exchange_pass"]]
        by_drive.append(dict(peer=peer, case=case, seed=seed, attempted_starts=len(rows),
                             warnings=sum(row["warning_pass"] for row in rows),
                             exchanges=len(passed),
                             median_elapsed_ms=median(row["elapsed_ms"] for row in passed) if passed else None))
    results = []
    for peer in ("A", "B"):
        for case in study.CASES:
            drives = [row for row in by_drive if row["case"] == case and row["peer"] == peer]
            if drives:
                latencies = [row["median_elapsed_ms"] for row in drives if row["exchanges"]]
                results.append(dict(peer=peer, case=case, scored_drives=len(drives),
                                    attempted_starts=sum(row["attempted_starts"] for row in drives),
                                    warnings=sum(row["warnings"] for row in drives),
                                    exchanges=sum(row["exchanges"] for row in drives),
                                    drives_with_exchange=len(latencies),
                                    median_elapsed_ms=median(latencies) if latencies else None))
    return by_drive, results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directions", type=Path, default=DIRECTIONS,
                        help="Pose records from the single-direction replay.")
    parser.add_argument("--output", type=Path,
                        default=RELEASE / "runs/optical_reply_and_placement/timed_reply")
    args = parser.parse_args()
    drives, saved = load_drives(), saved_direction_checks(args.directions)
    model = rays.RayModel(study.LampTable(), TILES)
    threshold = rays.target_snr(study.PRIMARY_TARGET, model.config, study.GUARD_DB)
    attempts, coverage = [], []
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs = [pool.submit(run_drive, key, frames, model, threshold, saved) for key, frames in drives.items()]
        for index, job in enumerate(jobs, 1):
            rows, diagnostics = job.result()
            attempts.extend(rows)
            coverage.extend(diagnostics)
            if index % 16 == 0:
                print(f"Replayed {index}/{len(jobs)} drives", flush=True)

    by_drive, results = summarize(attempts)
    beam_coverage = [dict(peer=peer, case=case,
                          reverse_nlos_poses=sum(row["reverse_nlos_poses"] for row in coverage
                                                 if row["peer"] == peer and row["case"] == case),
                          reverse_in_grid_poses=sum(row["reverse_in_grid_poses"] for row in coverage
                                                    if row["peer"] == peer and row["case"] == case))
                     for peer in ("A", "B") for case in study.CASES]
    with TRAFFIC.open("rb") as stream:
        digest = file_digest(stream, "sha256").hexdigest()
    settings = dict(archive_sha256=digest, total_drives=len(drives), tiles=TILES, gain=study.GAIN,
                    panel_height_m=study.SITE.panel_xyz[2], rate_bps=RATE_BPS,
                    margin_db=study.GUARD_DB, available_launch_w_sr=rays.TX_AXIS_W_SR,
                    warning_bytes=WARNING_BYTES, reply_bytes=REPLY_BYTES,
                    turnaround_ms=SWITCH_US / 1000, sample_interval_ms=SAMPLE_US / 1000,
                    assumed_total_elapsed_ms=TOTAL_US / 1000,
                    model="Guarded rate and ideal serialization at target rate; no framing, decoding, or signature overhead.",
                    schedule="Forward settings ready at release. Independent trial at each reciprocal NLOS start with complete sampled trace. Reply follows warning serialization and panel turnaround. Both enclosing samples must pass in the same mode for each message.")
    args.output.mkdir(parents=True, exist_ok=True)
    for name, rows in (("attempts", attempts), ("by_drive", by_drive), ("summary", results),
                       ("headlamp_coverage", beam_coverage)):
        write_rows(args.output / f"{name}.csv", rows)
    (args.output / "run.json").write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"results": results, "headlamp_coverage": beam_coverage, "settings": settings},
                     indent=2), flush=True)


if __name__ == "__main__":
    main()
