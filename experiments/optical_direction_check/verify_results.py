"""Recount the saved results without importing the ray runner."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path


def read(folder, name):
    with (folder / name).open(newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def verify(output: Path):
    metadata = json.loads((output / "run.json").read_text(encoding="utf-8"))
    launch = metadata["launch_w_sr_per_lamp"]
    rows = read(output, "per_pose.csv")
    assert len(rows) == metadata["per_pose_rows"]
    poses = defaultdict(dict)
    links = defaultdict(list)
    for row in rows:
        pair = row["sender"], row["receiver"]
        pose = row["case"], row["seed"], row["time_s"]
        assert pair not in poses[pose]
        poses[pose][pair] = row
        assert pair[0] != pair[1]
        for aperture in ("split", "full"):
            need = row[f"launch_{aperture}_w_sr"]
            assert (row[f"{aperture}_pass"] == "True") == (bool(need) and float(need) <= launch)
        links[row["case"], *pair].append(row)

    assert len({key[:2] for key in poses}) == metadata["drives"] == 96
    sender_rows, reversed_rows = defaultdict(list), defaultdict(list)
    for (case, seed, _), branches in poses.items():
        assert len(branches) == 6
        for sender in "ABC":
            outgoing = [row for pair, row in branches.items() if pair[0] == sender]
            assert len(outgoing) == 2
            both_nlos = all(row["building_blocks_direct"] == "True" for row in outgoing)
            joint_pass = all(row["split_pass"] == "True" for row in outgoing)
            assert all((row["both_direct_blocked"] == "True") == both_nlos for row in outgoing)
            assert all((row["joint_split_pass"] == "True") == joint_pass for row in outgoing)
            sender_rows[case, sender].append((seed, both_nlos, joint_pass))
        for car in "AB":
            forward = branches["C", car]
            reverse = branches[car, "C"]
            if forward["building_blocks_direct"] == reverse["building_blocks_direct"] == "True":
                reversed_rows[case, f"C-{car}"].append((seed, forward["full_pass"] == "True",
                                                       reverse["full_pass"] == "True"))

    summary = read(output, "per_sender.csv")
    assert len(summary) == len(sender_rows) == 9
    for row in summary:
        outcomes = sender_rows[row["case"], row["sender"]]
        counts = Counter(seed for seed, nlos, passed in outcomes if nlos and passed)
        any_nlos_counts = Counter(seed for seed, _, passed in outcomes if passed)
        assert len(counts) == int(row["both_nlos_joint_pass_drives"])
        assert sum(counts.values()) == int(row["both_nlos_joint_pass_ticks"])
        assert sum(nlos for _, nlos, _ in outcomes) == int(row["both_nlos_ticks"])
        assert len({seed for seed, nlos, _ in outcomes if nlos}) == int(row["both_nlos_drives"])
        assert len(any_nlos_counts) == int(row["one_or_two_nlos_joint_pass_drives"])
        assert sum(any_nlos_counts.values()) == int(row["one_or_two_nlos_joint_pass_ticks"])
    for row in read(output, "per_link.csv"):
        eligible = [link for link in links[row["case"], row["sender"], row["receiver"]]
                    if link["building_blocks_direct"] == "True"]
        assert len(eligible) == int(row["nlos_ticks"])
        for aperture in ("full", "split"):
            passes = [link for link in eligible if link[f"{aperture}_pass"] == "True"]
            assert len(passes) == int(row[f"nlos_{aperture}_ticks"])
            assert len({link["seed"] for link in passes}) == int(row[f"nlos_{aperture}_drives"])
    for row in read(output, "paired_reversal.csv"):
        values = reversed_rows[row["case"], row["pair"]]
        assert len(values) == int(row["matched_nlos_ticks"])
        assert sum(forward for _, forward, _ in values) == int(row["forward_full_ticks"])
        assert sum(reverse for _, _, reverse in values) == int(row["reverse_full_ticks"])
        assert sum(forward and reverse for _, forward, reverse in values) == int(row["both_feasible_ticks"])
        assert len({seed for seed, forward, reverse in values if forward and reverse}) == int(row["both_feasible_drives"])
    print(f"Verified {len(rows)} link records at {len(poses)} poses, all six directions, and all summaries.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    verify(parser.parse_args().results)


if __name__ == "__main__":
    main()
