"""Replay the published SUMO poses with each vehicle as the optical source."""

import argparse
import csv
import hashlib
import json
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from pathlib import Path
import sys


RELEASE = Path(__file__).resolve().parents[2]
ARCHIVED_MOTION = Path("runs/direction_check_inputs/motion")
CARS = {"A": "r", "B": "t", "C": "tx"}
BUDGET = 4096


def inputs_for(traffic):
    with (traffic / "traffic_index.csv").open(encoding="utf-8", newline="") as file:
        return [row for row in csv.DictReader(file) if row["split"] == "test"]


def analyze_drive(task, traffic, model):
    from sumo_poc import optics, optical_rays as rays
    from sumo_poc.compact_signalized.geometry import SITE
    from sumo_poc.compact_signalized.study_optics import poses_at, required
    from sumo_poc.optical_matched_aperture import BEAM, GAIN, GUARD_DB, PRIMARY_TARGET, TILE_NOISE_W
    from sumo_poc.optical_measurements import PERCENTILES
    import numpy as np

    def side(car):
        nx, ny = SITE.normal
        x, y, _ = SITE.panel_xyz
        return (car.x - x) * nx + (car.y - y) * ny

    def prefix(incident, outbound):
        signals = np.min(np.cumsum(incident * outbound, axis=1), axis=0)
        return rays.Branch(signals, np.cumsum(outbound**2), np.cumsum(outbound))

    threshold = rays.target_snr(PRIMARY_TARGET, model.config, GUARD_DB)
    output = []
    labels = tuple(CARS)
    for time, poses in poses_at(traffic, task["fcd"]):
        cars = {name: poses[key] for name, key in CARS.items()}
        blockers = tuple(poses.values())
        for sender in labels:
            source = cars[sender]
            targets = tuple(name for name in labels if name != sender)
            direct = {name: optics.direct_clear(source, cars[name], (), SITE, config=model.config)
                      for name in targets}
            modes = {name: 0 if side(source) * side(cars[name]) > 0 else 1 for name in targets}
            outgoing = {}
            outside = supported = False
            if not all(direct.values()):
                # The released ray model accepts one target per hemisphere. It can
                # evaluate two targets in the same hemisphere in two calls.
                reflection = [cars[name] for name in targets if modes[name] == 0]
                transmission = [cars[name] for name in targets if modes[name] == 1]
                if reflection and transmission:
                    geometry = rays.Geometry(source, reflection[0], transmission[0], SITE, blockers)
                    incident, transfers, supported, outside = model.paths_for_profiles(
                        geometry, BEAM, PERCENTILES)
                    outgoing = {name: transfers[modes[name]] for name in targets}
                else:
                    for name in targets:
                        target = cars[name]
                        geometry = rays.Geometry(source, target, target, SITE, blockers)
                        incident, transfers, supported, outside = model.paths_for_profiles(
                            geometry, BEAM, PERCENTILES)
                        outgoing[name] = transfers[modes[name]]
            branch_rows = []
            for index, name in enumerate(targets):
                target = cars[name]
                required_split = required_full = None
                receiver_tiles = None
                if outgoing:
                    element_slice = slice(modes[name] if modes[targets[0]] != modes[targets[1]] else index,
                                          None, 2)
                    outbound = outgoing[name]
                    receiver_tiles = int(np.count_nonzero(outbound))
                    if supported and not outside:
                        branch = prefix(incident[:, element_slice], outbound[element_slice])
                        required_split = required(branch, threshold, GAIN, TILE_NOISE_W)
                        branch = prefix(incident, outbound)
                        required_full = required(branch, threshold, GAIN, TILE_NOISE_W)
                branch_rows.append(dict(
                    seed=int(task["seed"]), case=task["case"], time_s=time,
                    sender=sender, receiver=name, mode="R" if modes[name] == 0 else "T",
                    building_blocks_direct=not direct[name], bus_present="bus" in poses,
                    source_panel_supported=supported, outside_beam_grid=outside,
                    receiver_visible_tiles=receiver_tiles, launch_split_w_sr=required_split,
                    launch_full_w_sr=required_full,
                    split_pass=required_split is not None and required_split <= rays.TX_AXIS_W_SR,
                    full_pass=required_full is not None and required_full <= rays.TX_AXIS_W_SR,
                ))
            for row in branch_rows:
                row["both_direct_blocked"] = not any(direct.values())
                row["joint_split_pass"] = all(branch["split_pass"] for branch in branch_rows)
                output.append(row)
    return output


def summarize(rows):
    links, joint = defaultdict(list), defaultdict(dict)
    paired = defaultdict(dict)
    for row in rows:
        case, seed, time = (row[key] for key in ("case", "seed", "time_s"))
        sender, target = row["sender"], row["receiver"]
        links[case, sender, target].append(row)
        joint[case, sender][seed, time] = row
        paired[case, seed, time][sender, target] = row
    per_link = []
    for (case, sender, target), values in sorted(links.items()):
        eligible = [row for row in values if row["building_blocks_direct"]]
        per_link.append(dict(case=case, sender=sender, receiver=target,
            modes_on_nlos_ticks="/".join(sorted({row["mode"] for row in eligible})),
            drives=len({row["seed"] for row in values}), nlos_ticks=len(eligible),
            nlos_drives=len({row["seed"] for row in eligible}),
            nlos_source_in_grid_ticks=sum(row["source_panel_supported"] and not row["outside_beam_grid"]
                                         for row in eligible),
            nlos_receiver_visible_ticks=sum(bool(row["receiver_visible_tiles"]) for row in eligible),
            nlos_link_scored_ticks=sum(row["launch_full_w_sr"] is not None for row in eligible),
            nlos_split_ticks=sum(row["split_pass"] for row in eligible),
            nlos_full_ticks=sum(row["full_pass"] for row in eligible),
            nlos_split_drives=len({row["seed"] for row in eligible if row["split_pass"]}),
            nlos_full_drives=len({row["seed"] for row in eligible if row["full_pass"]}),
            best_nlos_full_launch_w_sr=min((row["launch_full_w_sr"] for row in eligible
                                          if row["launch_full_w_sr"] is not None), default=None)))
    per_sender = []
    for (case, sender), group in sorted(joint.items()):
        values = list(group.values())
        any_nlos_joint = [row for row in values if row["joint_split_pass"]]
        both_nlos = [row for row in values if row["both_direct_blocked"]]
        per_sender.append(dict(case=case, sender=sender, drives=len({seed for seed, _ in group}),
            both_nlos_ticks=len(both_nlos), both_nlos_drives=len({row["seed"] for row in both_nlos}),
            both_nlos_joint_pass_ticks=sum(row["joint_split_pass"] for row in both_nlos),
            both_nlos_joint_pass_drives=len({row["seed"] for row in both_nlos if row["joint_split_pass"]}),
            one_or_two_nlos_joint_pass_ticks=len(any_nlos_joint),
            one_or_two_nlos_joint_pass_drives=len({row["seed"] for row in any_nlos_joint})))
    reversal = defaultdict(list)
    for (case, seed, time), group in paired.items():
        for car in ("A", "B"):
            fwd, rev = group["C", car], group[car, "C"]
            if fwd["building_blocks_direct"] and rev["building_blocks_direct"]:
                reversal[case, car].append((seed, fwd["full_pass"], rev["full_pass"]))
    matched = [dict(case=case, pair=f"C-{car}", matched_nlos_ticks=len(values),
                    forward_full_ticks=sum(forward for _, forward, _ in values),
                    reverse_full_ticks=sum(reverse for _, _, reverse in values),
                    both_feasible_ticks=sum(forward and reverse for _, forward, reverse in values),
                    both_feasible_drives=len({seed for seed, forward, reverse in values if forward and reverse}))
               for (case, car), values in sorted(reversal.items())]
    return per_link, per_sender, matched


def verify_forward(summary, release):
    with (release / "results/signalized_corner/optical_summary.csv").open(newline="", encoding="utf-8") as file:
        baseline = {row["case"]: row for row in csv.DictReader(file)
                    if row["mode"] == "active" and int(row["tiles"]) == BUDGET}
    for row in summary:
        if row["sender"] == "C":
            reference = baseline[row["case"]]
            for observed, published in (("drives", "episodes"), ("both_nlos_ticks", "nlos"),
                                        ("both_nlos_joint_pass_ticks", "passes"),
                                        ("both_nlos_joint_pass_drives", "episodes_joint_pass")):
                if row[observed] != int(reference[published]):
                    raise RuntimeError(f"Forward control differs for {row['case']}, {observed}: "
                                       f"{row[observed]} versus {reference[published]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release", type=Path, default=RELEASE)
    parser.add_argument("--traffic", type=Path, help="Path to the extracted motion traces")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    traffic = args.traffic or args.release / ARCHIVED_MOTION
    sys.path.insert(0, str(args.release.resolve()))
    from threadpoolctl import threadpool_limits
    from sumo_poc import optical_rays as rays
    from sumo_poc.compact_signalized.geometry import SITE
    from sumo_poc.optical_matched_aperture import BEAM, GAIN, GUARD_DB, PRIMARY_TARGET, TILE_NOISE_W
    from sumo_poc.optical_measurements import LampTable, PERCENTILES

    model = rays.RayModel(LampTable(), BUDGET)
    tasks = inputs_for(traffic)
    with threadpool_limits(limits=1), ThreadPoolExecutor(max_workers=args.workers) as pool:
        rows = []
        for index, result in enumerate(pool.map(lambda task: analyze_drive(task, traffic, model), tasks), 1):
            rows.extend(result)
            if index % 16 == 0:
                print(f"Replayed {index}/{len(tasks)} drives", flush=True)
    per_link, per_sender, matched = summarize(rows)
    verify_forward(per_sender, args.release)
    args.output.mkdir(parents=True, exist_ok=True)
    for filename, records in (("per_pose.csv", rows), ("per_link.csv", per_link),
                              ("per_sender.csv", per_sender), ("paired_reversal.csv", matched)):
        with (args.output / filename).open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=records[0].keys())
            writer.writeheader()
            writer.writerows(records)
    metadata = dict(drives=len(tasks), seed_range=[min(int(row["seed"]) for row in tasks),
                    max(int(row["seed"]) for row in tasks)], per_pose_rows=len(rows),
                    site=asdict(SITE), panel_tiles=BUDGET, launch_w_sr_per_lamp=rays.TX_AXIS_W_SR,
                    gain=GAIN, beam=asdict(BEAM), bandwidth_mhz=model.config.bandwidth_mhz,
                    target_mbps=PRIMARY_TARGET, guard_db=GUARD_DB,
                    tile_noise_w_rms=TILE_NOISE_W, headlamp_percentiles=PERCENTILES,
                    release_checksums_sha256=hashlib.sha256((args.release / "CHECKSUMS.sha256").read_bytes()).hexdigest(),
                    traffic_index_sha256=hashlib.sha256((traffic / "traffic_index.csv").read_bytes()).hexdigest(),
                    forward_control="Matches published C-to-A/B drive, tick and feasibility counts")
    (args.output / "run.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(f"Forward controls passed. Wrote {len(rows)} link-pose records.", flush=True)


if __name__ == "__main__":
    main()
