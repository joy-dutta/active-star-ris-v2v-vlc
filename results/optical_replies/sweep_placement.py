"""Check nearby roadside panel mounts on the archived junction trajectories."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path

import numpy as np

from replay_optical_reply import (
    DIRECTIONS, RELEASE, load_drives, saved_direction_checks, study, rays, optics,
)
from sumo_poc.compact_signalized.study_traffic import write_rows
from sumo_poc.optical_measurements import PERCENTILES


TILES = 4096
STEP_M = 0.25
RADIUS_M = 0.5
YAW_DEGREES = (-6, -3, 0, 3, 6)


@dataclass(frozen=True)
class Mount:
    dx: float
    dy: float
    yaw: int

    @property
    def scene(self):
        nx, ny = study.SITE.normal
        angle = math.radians(self.yaw)
        normal = (nx * math.cos(angle) - ny * math.sin(angle),
                  nx * math.sin(angle) + ny * math.cos(angle))
        x, y, z = study.SITE.panel_xyz
        return replace(study.SITE, panel_xyz=(x + self.dx, y + self.dy, z), normal_xy=normal)

    @property
    def fields(self):
        return dict(dx_m=self.dx, dy_m=self.dy, yaw_deg=self.yaw)


def panel_side(car, scene):
    x, y, _ = scene.panel_xyz
    nx, ny = scene.normal
    return (car.x - x) * nx + (car.y - y) * ny


def evaluate_source(model, scene, cars, sender, receivers, threshold):
    """Reuse the published source photometry, beam, blockers, and prefix allocation."""
    source = cars[sender]
    source_side = panel_side(source, scene)
    modes = {name: 0 if source_side * panel_side(cars[name], scene) > 0 else 1 for name in receivers}
    visible = tuple(cars.values())
    results = {}

    def score(name, inputs, transfer, illuminated, outside):
        full, split = False, False
        if illuminated and not outside:
            for method, selected in (("full", slice(None)), ("split", slice(modes[name], None, 2))):
                out = transfer[selected]
                signal = np.min(np.cumsum(inputs[:, selected] * out, axis=1), axis=0)
                prefix = rays.Branch(signal, np.cumsum(out**2), np.cumsum(out))
                launch = study.required(prefix, threshold, study.GAIN, study.TILE_NOISE_W)
                passed = launch is not None and launch <= rays.TX_AXIS_W_SR
                if method == "full":
                    full = passed
                else:
                    split = passed
        results[name] = (full, split, illuminated, outside)

    if len(receivers) == 2 and len(set(modes.values())) == 2:
        a, b = sorted(receivers, key=modes.get)
        geometry = rays.Geometry(source, cars[a], cars[b], scene, visible)
        inputs, outputs, illuminated, outside = model.paths_for_profiles(geometry, study.BEAM, PERCENTILES)
        for name in (a, b):
            score(name, inputs, outputs[modes[name]], illuminated, outside)
    else:
        for name in receivers:
            target = cars[name]
            geometry = rays.Geometry(source, target, target, scene, visible)
            inputs, outputs, illuminated, outside = model.paths_for_profiles(geometry, study.BEAM, PERCENTILES)
            score(name, inputs, outputs[modes[name]], illuminated, outside)
    return results


def b_could_reach_measured_azimuth(cars, model):
    """Conservative bound across every mount before testing individual rays."""
    x, y, _ = study.SITE.panel_xyz
    width = max(abs(model.offsets[:, 0]))
    a_limit = max(abs(model.table.azimuth[0]), abs(model.table.azimuth[-1]))
    car = cars["t"]
    fx, fy = car.forward
    for lx, ly, _ in optics._headlamps(car, model.config):
        dx, dy = x - lx, y - ly
        azimuth = abs(math.degrees(math.atan2(dx * fy - dy * fx, dx * fx + dy * fy)))
        slack = math.degrees(math.asin(min(1.0, (RADIUS_M + width) / max(math.hypot(dx, dy), 1e-12))))
        if azimuth <= a_limit + slack + 1e-9:
            return True
    return False


def scan_reverse_b(mount, candidates, model, threshold):
    scene = mount.scene
    counts = {case: Counter() for case in study.CASES}
    passes = set()
    for seed, case, time, cars in candidates:
        passed, _, illuminated, outside = evaluate_source(model, scene, cars, "t", ("tx",), threshold)["tx"]
        row = counts[case]
        row["poses_any_in_grid"] += illuminated
        row["poses_in_grid_without_outside_rays"] += illuminated and not outside
        row["poses_partial_grid"] += illuminated and outside
        row["passes_b_to_c"] += passed
        if passed:
            passes.add((seed, case, time))
    return counts, passes


def check_other_paths(mount, drives, saved, model, threshold, b_passes, reference_joint):
    scene = mount.scene
    by_case = {case: Counter() for case in study.CASES}
    matched_a, joint_drives, matched_b, all_directions = (set() for _ in range(4))
    physical_contacts = {case: Counter() for case in study.CASES}
    nx, ny = scene.normal
    tangent = np.array((-ny, nx, 0.0))
    edge = float(max(abs(model.offsets[:, 0])) + rays.RECONSTRUCTION.aperture_element_m / 2)
    panel_start = np.asarray(scene.panel_xyz) - edge * tangent
    panel_end = np.asarray([np.asarray(scene.panel_xyz) + edge * tangent])
    for (seed, case), poses in drives.items():
        for time, cars in poses.items():
            physical_contacts[case]["poses_panel_segment_intersects_obstacle"] += not rays.clear(
                panel_start, panel_end, scene.buildings, cars.values()
            )[0]
            key = seed, case, time
            a_nlos = saved[*key, "C", "A"]["building_blocks_direct"] == "True"
            b_nlos = saved[*key, "C", "B"]["building_blocks_direct"] == "True"
            a_reverse_nlos = saved[*key, "A", "C"]["building_blocks_direct"] == "True"
            if not (a_nlos or b_nlos):
                continue
            c = by_case[case]
            targets = tuple(name for name, eligible in (("r", a_nlos), ("t", b_nlos)) if eligible)
            forward = evaluate_source(model, scene, cars, "tx", targets, threshold)
            a_full, a_split, _, _ = forward.get("r", (False,) * 4)
            b_full, b_split, _, _ = forward.get("t", (False,) * 4)
            mode_r = panel_side(cars["tx"], scene) * panel_side(cars["r"], scene) > 0
            mode_t = panel_side(cars["tx"], scene) * panel_side(cars["t"], scene) < 0
            joint = a_split and b_split and mode_r and mode_t
            if joint:
                c["joint_c_to_a_and_b_poses"] += 1
                c["retained_reference_joint_poses"] += key in reference_joint
                joint_drives.add((seed, case))
            if a_full and a_reverse_nlos:
                a_return = evaluate_source(model, scene, cars, "r", ("tx",), threshold)["tx"][0]
                if a_return:
                    c["c_a_both_directions_poses"] += 1
                    matched_a.add((seed, case))
            else:
                a_return = False
            if b_full and key in b_passes:
                c["c_b_both_directions_poses"] += 1
                matched_b.add((seed, case))
                if joint and a_return:
                    c["all_paths_poses"] += 1
                    all_directions.add((seed, case))
    return [dict(**mount.fields, case=case,
                 joint_c_to_a_and_b_poses=by_case[case]["joint_c_to_a_and_b_poses"],
                 retained_reference_joint_poses=by_case[case]["retained_reference_joint_poses"],
                 joint_c_to_a_and_b_drives=sum(c == case for _, c in joint_drives),
                 c_a_both_directions_poses=by_case[case]["c_a_both_directions_poses"],
                 c_a_both_directions_drives=sum(c == case for _, c in matched_a),
                 c_b_both_directions_poses=by_case[case]["c_b_both_directions_poses"],
                 c_b_both_directions_drives=sum(c == case for _, c in matched_b),
                 all_paths_poses=by_case[case]["all_paths_poses"],
                 all_paths_drives=sum(c == case for _, c in all_directions),
                 **physical_contacts[case]) for case in study.CASES]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directions", type=Path, default=DIRECTIONS,
                        help="Pose records from the single-direction replay.")
    parser.add_argument("--output", type=Path,
                        default=RELEASE / "runs/optical_reply_and_placement/placement")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = rays.RayModel(study.LampTable(), TILES)
    threshold = rays.target_snr(study.PRIMARY_TARGET, model.config, study.GUARD_DB)
    drives, saved = load_drives(), saved_direction_checks(args.directions)
    mounts = [Mount(ix * STEP_M, iy * STEP_M, yaw)
              for ix in range(-2, 3) for iy in range(-2, 3) if ix**2 + iy**2 <= 4
              for yaw in YAW_DEGREES]
    reference_joint = {
        key[:3] for key, row in saved.items()
        if key[3:] == ("C", "A") and row["both_direct_blocked"] == row["joint_split_pass"] == "True"
    }
    b_nlos = Counter()
    b_candidates = []
    for (seed, case), poses in drives.items():
        for time, cars in poses.items():
            if saved[seed, case, time, "B", "C"]["building_blocks_direct"] == "True":
                b_nlos[case] += 1
                if b_could_reach_measured_azimuth(cars, model):
                    b_candidates.append((seed, case, time, cars))
    azimuth_candidates = Counter(case for _, case, _, _ in b_candidates)
    reverse_rows, passing = [], {}
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {m: pool.submit(scan_reverse_b, m, b_candidates, model, threshold) for m in mounts}
        for index, (mount, job) in enumerate(jobs.items(), 1):
            counts, b_passes = job.result()
            passing[mount] = b_passes
            for case in study.CASES:
                values = counts[case]
                reverse_rows.append(dict(**mount.fields, case=case,
                                         b_nlos_poses=b_nlos[case],
                                         b_azimuth_candidate_poses=azimuth_candidates[case],
                                         poses_any_in_grid=values["poses_any_in_grid"],
                                         poses_in_grid_without_outside_rays=values["poses_in_grid_without_outside_rays"],
                                         poses_partial_grid=values["poses_partial_grid"],
                                         passes_b_to_c=values["passes_b_to_c"],
                                         drives_b_to_c=len({s for s, c, _ in b_passes if c == case})))
            if index % 13 == 0:
                print(f"Screened {index}/{len(mounts)} mounting layouts for B to C.", flush=True)
    write_rows(args.output / "b_to_c_sweep.csv", reverse_rows)

    controls = {Mount(0, 0, yaw) for yaw in (-3, 0, 3)}
    controls.update(Mount(x, y, 0) for x, y in ((-.5, 0), (.5, 0), (0, -.5), (0, .5)))
    selected = [m for m in mounts if m in controls or passing[m]]
    forward_rows = []
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {m: pool.submit(check_other_paths, m, drives, saved, model, threshold, passing[m],
                               reference_joint) for m in selected}
        for mount, job in jobs.items():
            forward_rows.extend(job.result())
            print(f"Checked preservation at {mount}.", flush=True)
    baseline = {row["case"]: row for row in forward_rows
                if row["dx_m"] == row["dy_m"] == row["yaw_deg"] == 0}
    expected = {"straight": (239, 826), "turning": (234, 826), "bus": (24, 700)}
    for case, (joint, ac) in expected.items():
        if (baseline[case]["joint_c_to_a_and_b_poses"],
            baseline[case]["c_a_both_directions_poses"]) != (joint, ac):
            raise RuntimeError(f"Original mounting does not recover the published controls in {case}.")
    write_rows(args.output / "path_preservation.csv", forward_rows)
    (args.output / "run.json").write_text(json.dumps(dict(
        drives=len(drives), panel_height_m=study.SITE.panel_xyz[2], panel_tiles=TILES,
        max_translation_m=RADIUS_M, translation_grid_step_m=STEP_M, yaw_degrees=YAW_DEGREES,
        layouts_screened=len(mounts), layouts_with_b_to_c_rate_pass=sum(map(bool, passing.values())),
        other_paths_checked_at=len(selected), gain=study.GAIN, guarded_rate_mbps=study.PRIMARY_TARGET,
        guard_db=study.GUARD_DB, verified_original_mount=True
    ), indent=2) + "\n", encoding="utf-8")
    print("Verified the original mounting controls.", flush=True)


if __name__ == "__main__":
    main()
