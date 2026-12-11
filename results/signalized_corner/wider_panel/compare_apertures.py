"""Replay the Fig. 6 test drives with the reference and wider active panels."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from hashlib import file_digest
from io import TextIOWrapper
import json
import math
from pathlib import Path
from statistics import mean, median
import sys
from zipfile import ZipFile

import numpy as np

REPOSITORY = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPOSITORY))

from sumo_poc import optical_rays as rays
from sumo_poc.compact_signalized import study_optics as study
from sumo_poc.compact_signalized.study_traffic import write_rows


TRAFFIC = REPOSITORY / "data/signalized_corner/replay_inputs.zip"
SAVED_RESULTS = REPOSITORY / "results/signalized_corner/raw_records.zip"
SIZES = (4096, 8192)


def read_csv(archive, member):
    with archive.open(member) as data, TextIOWrapper(data, encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def load_drives():
    drives = {}
    with ZipFile(TRAFFIC) as archive:
        index = read_csv(archive, "motion/traffic_index.csv")
        for row in index:
            if row["split"] == "test":
                with archive.open("motion/" + row["fcd"]) as stream:
                    frames = study.read_trajectory(stream)
                key = int(row["seed"]), row["case"]
                drives[key] = {
                    time: cars for time, cars in frames
                    if study.DEPART <= time < study.NORTH_GREEN_END
                }
    if len(drives) != 96 or any(not frames for frames in drives.values()):
        raise ValueError("Expected the 96 held-out drives used for Fig. 6.")
    return drives


def make_panels():
    table = study.LampTable()
    reference, wider = (rays.RayModel(table, size) for size in SIZES)
    pitch = rays.RECONSTRUCTION.pitch_m
    offsets = [((column - 63.5) * pitch, (row - 31.5) * pitch)
               for column in range(128) for row in range(64)]
    offsets.sort(key=lambda xy: (math.hypot(*xy), xy))
    wider.offsets = np.array(offsets)
    modes = {xy: index % 2 for index, xy in enumerate(offsets)}
    if len(modes) != 8192 or any(modes[tuple(xy)] != index % 2
                                for index, xy in enumerate(reference.offsets)):
        raise ValueError("The wider layout must preserve the existing tiles and path assignments.")
    if not np.array_equal(np.unique(reference.offsets[:, 1]), np.unique(wider.offsets[:, 1])):
        raise ValueError("The two layouts must use the same tile heights.")
    return reference, wider


def score_drive(key, trajectory, models, threshold):
    seed, case = key
    rows = []
    for time, cars in trajectory.items():
        geometry = rays.Geometry(
            cars["tx"], cars["r"], cars["t"], study.SITE, tuple(cars.values())
        )
        eligible = study.nlos(geometry, models[0].config)
        row = dict(seed=seed, case=case, time_s=time,
                   both_direct_paths_blocked=eligible, bus_present="bus" in cars)
        for model in models:
            if eligible:
                outside, branches = study.paths(model, geometry)
                requirements = [study.required(branch, threshold, study.GAIN, study.TILE_NOISE_W)
                                for branch in branches] if not outside else [None, None]
                status = ("outside_source_grid" if outside else
                          "no_joint_modeled_path" if None in requirements else "scored")
            else:
                requirements = [None, None]
                status = "direct_path_visible"
            size = model.budget
            row[f"status_{size}"] = status
            row[f"active_a_{size}"], row[f"active_b_{size}"] = requirements
            row[f"pass_active_{size}"] = (
                status == "scored" and max(requirements) <= rays.TX_AXIS_W_SR
            )
        rows.append(row)
    return rows


def verify_reference(rows):
    with ZipFile(SAVED_RESULTS) as archive:
        saved = read_csv(archive, "optics/optical_timeseries.csv")
    by_pose = {(int(row["seed"]), row["case"], float(row["time_s"])): row for row in saved}
    if len(by_pose) != len(saved) or len(saved) != len(rows):
        raise ValueError("The replay frame count differs from the published experiment.")
    for row in rows:
        key = row["seed"], row["case"], row["time_s"]
        expected = by_pose.pop(key)
        for field in ("both_direct_paths_blocked", "bus_present", "status_4096", "pass_active_4096"):
            if str(row[field]) != expected[field]:
                raise ValueError(f"Reference replay differs at {key}, field {field}.")
        for field in ("active_a_4096", "active_b_4096"):
            value = row[field]
            if value is None and expected[field] == "":
                continue
            if value is None or not expected[field] or not math.isclose(
                value, float(expected[field]), rel_tol=1e-12
            ):
                raise ValueError(f"Reference launch threshold differs at {key}, field {field}.")


def compare_bus(rows_by_drive, drives):
    matched = blocked = restored = 0
    for seed, case in drives:
        if case != "bus":
            continue
        without = seed, "turning"
        with_bus = seed, "bus"
        turn = {row["time_s"]: row for row in rows_by_drive[without]}
        for row in rows_by_drive[with_bus]:
            time = row["time_s"]
            if time not in turn or any(drives[without][time][car] != drives[with_bus][time][car]
                                       for car in ("tx", "r", "t")):
                continue
            matched += 1
            if (turn[time]["pass_active_4096"] and row["bus_present"]
                    and row["status_4096"] == "no_joint_modeled_path"
                    and row["active_b_4096"] is None):
                blocked += 1
                restored += int(row["pass_active_8192"])
    return {"matched_turn_bus_frames": matched, "bus_blocks_baseline_b_when_turn_passes": blocked,
            "wider_passes_on_those_blocked_frames": restored}


def summarize(rows_by_drive):
    by_drive = []
    for (seed, case), rows in rows_by_drive.items():
        drive = dict(seed=seed, case=case)
        for size in SIZES:
            times = [row["time_s"] for row in rows if row[f"pass_active_{size}"]]
            drive[f"passes_{size}"] = len(times)
            drive[f"first_pass_s_{size}"] = times[0] if times else None
            drive[f"longest_s_{size}"] = round(study.longest_span(times), 6)
        drive["longest_gain_s"] = round(drive["longest_s_8192"] - drive["longest_s_4096"], 6)
        by_drive.append(drive)

    summary = []
    for case in study.CASES:
        drives = [row for row in by_drive if row["case"] == case]
        rows = [row for key, trace in rows_by_drive.items() if key[1] == case for row in trace]
        common = [row for row in rows if row["status_4096"] == row["status_8192"] == "scored"]
        new_passes = [row for row in rows if row["pass_active_8192"] and not row["pass_active_4096"]]
        result = dict(case=case, drives=len(drives),
                      nlos_frames=sum(row["both_direct_paths_blocked"] for row in rows),
                      common_supported_frames=len(common))
        for size in SIZES:
            durations = [drive[f"longest_s_{size}"] for drive in drives]
            passing = [drive for drive in drives if drive[f"passes_{size}"]]
            result.update({
                f"drives_with_window_{size}": len(passing),
                f"passing_frames_{size}": sum(row[f"pass_active_{size}"] for row in rows),
                f"passing_common_frames_{size}": sum(row[f"pass_active_{size}"] for row in common),
                f"outside_source_grid_frames_{size}":
                    sum(row[f"status_{size}"] == "outside_source_grid" for row in rows),
                f"mean_longest_s_{size}": round(mean(durations), 6),
                f"median_longest_s_{size}": median(durations),
                f"median_longest_s_among_passing_{size}":
                    median(drive[f"longest_s_{size}"] for drive in passing) if passing else None,
                f"max_longest_s_{size}": max(durations),
            })
        differences = [drive["longest_gain_s"] for drive in drives]
        result.update(
            drives_longer=sum(delta > 0 for delta in differences),
            drives_shorter=sum(delta < 0 for delta in differences),
            median_paired_longest_gain_s=median(differences),
            new_passes_already_supported=sum(row["status_4096"] == "scored" for row in new_passes),
            new_passes_newly_supported=sum(row["status_4096"] == "no_joint_modeled_path"
                                          for row in new_passes),
            new_passes_old_outside_grid=sum(row["status_4096"] == "outside_source_grid"
                                           for row in new_passes),
            old_passes_lost=sum(row["pass_active_4096"] and not row["pass_active_8192"]
                                for row in rows),
        )
        summary.append(result)
    return by_drive, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=REPOSITORY / "runs/wider_panel")
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()

    drives = load_drives()
    models = make_panels()
    threshold = rays.target_snr(study.PRIMARY_TARGET, models[0].config, study.GUARD_DB)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        pending = {key: pool.submit(score_drive, key, trace, models, threshold)
                   for key, trace in drives.items()}
        rows_by_drive = {}
        for key, job in pending.items():
            rows_by_drive[key] = job.result()
            if len(rows_by_drive) % 12 == 0:
                print(f"Replayed {len(rows_by_drive)}/{len(drives)} drives", flush=True)

    rows = [row for trace in rows_by_drive.values() for row in trace]
    verify_reference(rows)
    by_drive, summary = summarize(rows_by_drive)
    bus = compare_bus(rows_by_drive, drives)
    with TRAFFIC.open("rb") as stream:
        traffic_hash = file_digest(stream, "sha256").hexdigest()
    metadata = dict(
        replay_sha256=traffic_hash, verified_4096_frames=len(rows), panel_center_m=study.SITE.panel_xyz,
        pitch_m=rays.RECONSTRUCTION.pitch_m, grid_columns_rows={4096: [64, 64], 8192: [128, 64]},
        lowest_tile_center_m=float(models[-1].offsets[:, 1].min() + study.SITE.panel_xyz[2]),
        gain=study.GAIN, target_mbps_per_receiver=study.PRIMARY_TARGET, margin_db=study.GUARD_DB,
        launch_w_sr_rms=rays.TX_AXIS_W_SR, tile_noise_w_rms=study.TILE_NOISE_W,
        window_definition="Longest contiguous passing span between samples taken every 0.1 s.",
        existing_tiles_keep_their_reflection_or_transmission_assignment=True, **bus,
    )
    args.output.mkdir(parents=True, exist_ok=True)
    write_rows(args.output / "size_comparison.csv", summary)
    write_rows(args.output / "by_drive.csv", by_drive)
    write_rows(args.output / "by_frame.csv", rows)
    (args.output / "run.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"run": metadata, "results": summary}, indent=2), flush=True)


if __name__ == "__main__":
    main()
