"""Recount the optical reply and placement results with the Python standard library."""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import median


CASES = ("straight", "turning", "bus")
DRIVES_PER_CASE = 32


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def index(rows, keys):
    indexed = {tuple(row[key] for key in keys): row for row in rows}
    require(len(indexed) == len(rows), f"Duplicate rows for {', '.join(keys)}")
    return indexed


def verify_directions(path):
    rows = index(read_csv(path), ("case", "pair"))
    require(set(rows) == {(case, pair) for case in CASES for pair in ("C-A", "C-B")},
            "The direction report must cover both vehicle pairs in all three cases")
    for case, feasible in zip(CASES, (826, 826, 700), strict=True):
        ac = rows[case, "C-A"]
        require(int(ac["both_feasible_drives"]) == DRIVES_PER_CASE
                and int(ac["both_feasible_ticks"]) == feasible,
                f"The paired C-A opportunities differ in {case}")
        bc = rows[case, "C-B"]
        require(int(bc["forward_full_ticks"]) > 0 and int(bc["reverse_full_ticks"]) == 0
                and int(bc["both_feasible_ticks"]) == int(bc["both_feasible_drives"]) == 0,
                f"The direction outcomes for C-B differ in {case}")


def verify_reply(folder):
    run = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    serialization_ms = (run["warning_bytes"] + run["reply_bytes"]) * 8_000 / run["rate_bps"]
    duration_ms = run["turnaround_ms"] + serialization_ms
    require(math.isclose(duration_ms, run["assumed_total_elapsed_ms"]),
            "The modeled reply duration does not match the payloads and panel delay")

    attempts = index(read_csv(folder / "attempts.csv"), ("peer", "case", "seed", "start_s"))
    by_drive = index(read_csv(folder / "by_drive.csv"), ("peer", "case", "seed"))
    summaries = index(read_csv(folder / "summary.csv"), ("peer", "case"))
    coverage = index(read_csv(folder / "headlamp_coverage.csv"), ("peer", "case"))
    require(set(summaries) == {("A", case) for case in CASES}
            and set(coverage) == {(peer, case) for peer in ("A", "B") for case in CASES},
            "Unexpected reply or coverage summaries")
    require(len(by_drive) == run["total_drives"] == DRIVES_PER_CASE * len(CASES),
            "The timed replay must include 32 drives per case")

    attempts_by_drive = defaultdict(list)
    for row in attempts.values():
        require(row["warning_pass"] in ("True", "False") and row["exchange_pass"] in ("True", "False"),
                "An attempt contains an invalid pass flag")
        if row["exchange_pass"] == "True":
            require(row["warning_pass"] == "True" and math.isclose(float(row["elapsed_ms"]), duration_ms),
                    "An exchange passed without a warning or has an unexpected duration")
        else:
            require(row["elapsed_ms"] == "", "A failed exchange has a completion time")
        attempts_by_drive[row["peer"], row["case"], row["seed"]].append(row)
    require(set(attempts_by_drive) == set(by_drive), "The reply attempts and drive summaries differ")

    actual = defaultdict(lambda: defaultdict(int))
    for (peer, case, seed), attempts_in_drive in attempts_by_drive.items():
        drive = by_drive[peer, case, seed]
        completed = [float(row["elapsed_ms"]) for row in attempts_in_drive if row["exchange_pass"] == "True"]
        counts = dict(attempted_starts=len(attempts_in_drive),
                      warnings=sum(row["warning_pass"] == "True" for row in attempts_in_drive),
                      exchanges=len(completed))
        require(all(int(drive[field]) == value for field, value in counts.items()),
                f"Drive {seed} in {case} differs from its attempt records")
        require(completed and math.isclose(float(drive["median_elapsed_ms"]), median(completed)),
                f"Drive {seed} in {case} lacks an exchange or has an unexpected duration")
        actual[case]["scored_drives"] += 1
        actual[case]["drives_with_exchange"] += bool(completed)
        for field, value in counts.items():
            actual[case][field] += value

    for case, completed, nlos_b in zip(CASES, (794, 794, 668), (722, 713, 713), strict=True):
        summary = summaries["A", case]
        require(all(int(summary[field]) == value for field, value in actual[case].items())
                and actual[case]["scored_drives"] == DRIVES_PER_CASE
                and actual[case]["attempted_starts"] == 1591 and actual[case]["exchanges"] == completed
                and math.isclose(float(summary["median_elapsed_ms"]), duration_ms),
                f"The timed reply totals differ in {case}")
        b = coverage["B", case]
        require(int(b["reverse_nlos_poses"]) == nlos_b and int(b["reverse_in_grid_poses"]) == 0,
                f"B has unexpected reverse coverage in {case}")

    return duration_ms


def verify_placement(folder):
    run = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    grid = read_csv(folder / "b_to_c_sweep.csv")
    keys = ("dx_m", "dy_m", "yaw_deg", "case")
    columns = ("poses_any_in_grid", "poses_in_grid_without_outside_rays",
               "poses_partial_grid", "passes_b_to_c", "drives_b_to_c")
    spacing = run["translation_grid_step_m"]
    distance = run["max_translation_m"]
    steps = round(distance / spacing)
    layouts = {(dx * spacing, dy * spacing, yaw)
               for dx in range(-steps, steps + 1) for dy in range(-steps, steps + 1)
               if math.hypot(dx * spacing, dy * spacing) <= distance
               for yaw in run["yaw_degrees"]}
    require(len(layouts) == run["layouts_screened"] == 65
            and len(index(grid, keys)) == len(layouts) * len(CASES),
            "The placement sweep does not cover the announced grid")
    checked = {(float(r["dx_m"]), float(r["dy_m"]), float(r["yaw_deg"]), r["case"]) for r in grid}
    require(checked == {(*layout, case) for layout in layouts for case in CASES}
            and all(int(row[name]) == 0 for row in grid for name in columns)
            and run["layouts_with_b_to_c_rate_pass"] == 0,
            "The placement coverage or B-C outcomes differ from the sweep summary")

    preservation = index(read_csv(folder / "path_preservation.csv"), keys)
    layouts_checked = {key[:3] for key in preservation}
    require(len(layouts_checked) == run["other_paths_checked_at"] == 7
            and set(preservation) == {(*layout, case) for layout in layouts_checked for case in CASES},
            "The other-path comparison must cover seven layouts in all three road cases")
    baseline = {row["case"]: row for row in preservation.values()
                if all(float(row[key]) == 0 for key in keys[:3])}
    require(set(baseline) == set(CASES) and run["verified_original_mount"],
            "The original mount control is missing")
    for case, joint_drives, joint_poses, ac_poses in zip(CASES, (32, 32, 10), (239, 234, 24),
                                                       (826, 826, 700), strict=True):
        row = baseline[case]
        require(int(row["joint_c_to_a_and_b_drives"]) == joint_drives
                and int(row["joint_c_to_a_and_b_poses"]) == joint_poses
                and int(row["retained_reference_joint_poses"]) == joint_poses
                and int(row["c_a_both_directions_drives"]) == DRIVES_PER_CASE
                and int(row["c_a_both_directions_poses"]) == ac_poses,
                f"The original mount does not reproduce the control in {case}")
    for layout in layouts_checked:
        if all(float(value) == 0 for value in layout):
            continue
        require(any(int(preservation[*layout, case]["joint_c_to_a_and_b_drives"])
                    < int(baseline[case]["joint_c_to_a_and_b_drives"]) for case in CASES),
                f"Relative to the original mount, the joint drive count for {layout} does not decline")


SAVED_RESULTS = Path(__file__).resolve().parent / "results"


def verify(results):
    directions = SAVED_RESULTS.parent / "directions" if results.resolve() == SAVED_RESULTS else results / "directions"
    verify_directions(directions / "paired_reversal.csv")
    duration_ms = verify_reply(results / "timed_reply")
    verify_placement(results / "placement")
    print(f"Verified the 96-drive direction and reply checks, the {duration_ms:.3f} ms modeled exchange, "
          "and the 65-layout placement sweep with seven other-path comparisons.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", nargs="?", type=Path, default=SAVED_RESULTS)
    verify(parser.parse_args().results)


if __name__ == "__main__":
    main()
