"""Recount the saved local packet and feedback summaries without simulation tools."""

import csv
import json
import math
from pathlib import Path
import sys


def read(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def number(row, field):
    return float(row.get(field) or 0)


def equal(a, b):
    assert math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12), (a, b)


def verify(folder):
    index = folder.parent / "output_aliases.json"
    aliases = json.loads(index.read_text(encoding="utf-8")) if index.is_file() else {}
    run_files = {
        Path(name).name: folder.parent / target
        for name, target in aliases.items() if Path(name).parent.as_posix() == folder.name
    }
    for name, target in run_files.items():
        assert not (folder / name).exists() and target.is_file(), (name, target)

    def output(name):
        return run_files.get(name, folder / name)

    meta = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    assert meta["elapsed_seconds"] > 0
    assert meta["wire"]["signed_alert_bytes"] == [471]
    assert meta["wire"]["signed_pilot_bytes"] == [151]
    assert meta["wire"]["frame_chips"] == [8684]
    summaries = {}
    keys_for_comparison = {}
    for row in read(folder / "summary.csv"):
        suite, exposure, mode, scene, method = (row[k] for k in ("suite", "exposure", "mode", "scene", "method"))
        stem = f"{suite}_{exposure}_{mode}_{method}"
        original = read(output(f"{stem}_packets.csv"))
        packets = [p for p in original if scene == "all" or p["scenario"] == scene]
        counters = [r for r in read(output(f"{stem}_counts.csv")) if scene == "all" or r["scenario"] == scene]
        assert len(packets) == int(row["packets"])
        keys = {(p["seed"], p["scenario"], p["release_s"]) for p in packets}
        assert len(keys) == len(packets)
        group = suite, exposure, mode, scene
        assert keys_for_comparison.setdefault(group, keys) == keys
        for p in packets:
            assert int(p["joint_verified"]) == (int(p["r_verified"]) & int(p["t_verified"]))
            assert int(p["attempts"]) == 2
            assert 0 <= float(p["expected_header_ideal"]) <= 1
        total = sum(int(p["joint_verified"]) for p in packets)
        assert total == int(row["both_verified"])
        equal(total / len(packets), float(row["joint_verified_rate"]))
        mean_cost = sum(number(x, "cost_sum") for x in counters) / sum(number(x, "cost_samples") for x in counters)
        equal(mean_cost, float(row["mean_panel_cost"]))
        assert not sum(number(x, "security_rejections") for x in counters)
        summaries[(*group, method)] = row
    metrics = {"joint_verified": "joint_verified_rate",
               "expected_header_ideal": "expected_header_ideal", "mean_panel_cost": "mean_panel_cost"}
    for row in read(folder / "paired_intervals.csv"):
        group = tuple(row[k] for k in ("suite", "exposure", "mode", "scene"))
        field = metrics[row["metric"]]
        delta = number(summaries[(*group, "physical")], field) - number(summaries[(*group, row["reference"])], field)
        equal(delta, float(row["ridge_minus_reference"]))
        assert float(row["lower95"]) <= float(row["upper95"])
    feedback = read(folder / "radio_feedback.csv")
    for row in feedback:
        n = lambda k: number(row, k)
        equal(n("pilot_opportunities"), n("pilot_unobserved") + n("radio_reports_sent"))
        equal(n("radio_reports_sent"), n("radio_reports_verified") + n("radio_reports_lost") + n("radio_reports_rejected"))
    settings = {path.name for path in folder.glob("*_selected.json")}
    settings.update(name for name in run_files if name.endswith("_selected.json"))
    for name in sorted(settings):
        suite = name.removesuffix("_selected.json")
        for row in json.loads(output(name).read_text(encoding="utf-8")).values():
            assert row["mean_panel_cost"] <= meta["validation_mean_cost_limit"][suite] + 1e-12
    print(f"{folder.name}: {len(summaries)} summary rows, {len(feedback)} feedback groups, "
          f"{len(keys_for_comparison)} paired groups verified")


if __name__ == "__main__":
    for argument in sys.argv[1:]:
        verify(Path(argument))
