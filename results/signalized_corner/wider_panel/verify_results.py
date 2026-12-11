"""Recount the wider-panel results from the saved frames."""

import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
from statistics import median


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def longest_window(ticks):
    """Elapsed time between the first and last passing tick in one window."""
    longest = span = 0
    for a, b in zip(ticks, ticks[1:]):
        span = span + 1 if b - a == 1 else 0
        longest = max(longest, span)
    return longest / 10


def verify(folder):
    summary = {row["case"]: row for row in read_csv(folder / "size_comparison.csv")}
    drives = {(row["case"], row["seed"]): row for row in read_csv(folder / "by_drive.csv")}
    frames = read_csv(folder / "by_frame.csv")
    settings = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    by_drive = defaultdict(dict)
    for row in frames:
        times = by_drive[row["case"], row["seed"]]
        tick = round(float(row["time_s"]) * 10)
        assert tick not in times, row
        times[tick] = row
    assert len(frames) == settings["verified_4096_frames"] == 7200
    assert len(drives) == 96 and drives.keys() == by_drive.keys()

    for case in ("straight", "turning", "bus"):
        case_drives = [key for key in by_drive if key[0] == case]
        assert len(case_drives) == int(summary[case]["drives"]) == 32
        for tiles in (4096, 8192):
            frame_count = passing_drives = 0
            spans = []
            for key in case_drives:
                ticks = sorted(t for t, row in by_drive[key].items() if row[f"pass_active_{tiles}"] == "True")
                span = longest_window(ticks)
                assert len(ticks) == int(drives[key][f"passes_{tiles}"])
                assert span == float(drives[key][f"longest_s_{tiles}"])
                frame_count += len(ticks)
                passing_drives += bool(ticks)
                spans.append(span)
            assert frame_count == int(summary[case][f"passing_frames_{tiles}"])
            assert passing_drives == int(summary[case][f"drives_with_window_{tiles}"])
            assert median(spans) == float(summary[case][f"median_longest_s_{tiles}"])
    bus = [row for (case, _), row in drives.items() if case == "bus"
           and int(row["passes_4096"]) and int(row["passes_8192"])]
    assert len(bus) == 10
    assert tuple(median(float(row[f"longest_s_{tiles}"]) for row in bus)
                 for tiles in (4096, 8192)) == (0.1, 0.2)

    blocked = []
    for (case, seed), times in by_drive.items():
        if case == "bus":
            turn = by_drive["turning", seed]
            blocked.extend(row for tick, row in times.items()
                           if tick in turn and turn[tick]["pass_active_4096"] == "True"
                           and row["bus_present"] == "True"
                           and row["status_4096"] == "no_joint_modeled_path"
                           and not row["active_b_4096"])
    assert len(blocked) == settings["bus_blocks_baseline_b_when_turn_passes"] == 195
    assert sum(row["pass_active_8192"] == "True" for row in blocked) == settings["wider_passes_on_those_blocked_frames"] == 0
    print("Verified the 4,096- and 8,192-tile results on 96 drives and 195 matched bus-blocked positions.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", nargs="?", type=Path, default=Path(__file__).resolve().parent)
    verify(parser.parse_args().results)
