"""Reconcile the daylight comparison and confirmation against their saved raw rows."""

import argparse
from collections import defaultdict
import json
from math import isclose
from pathlib import Path
from statistics import mean

from .study_verify import read


def seeds(study):
    return {part:set(values) for part,values in json.loads((study/"traffic_manifest.json").read_text(encoding="utf-8"))["splits"].items()}


def check_optics(study,test_seeds):
    rows = read(study,"optics/glare_optical_timeseries.csv")
    assert len(rows)==len(test_seeds)*75*4*4
    keys = ("C_to_panel_m","panel_to_A_m","panel_to_B_m")
    comparison = defaultdict(dict)
    smaller_support = set()
    for row in rows:
        if row["mode"]=="active" and row["tiles"]=="4096":
            comparison[row["exposure"]][row["seed"],row["time_s"]] = row
        if row["mode"]=="active" and row["tiles"]=="1024" and row["supported"]=="True":
            smaller_support.add((row["seed"],row["time_s"]))
    assert {int(key[0]) for key in comparison["diffuse_only"]}==test_seeds
    for key,diffuse in comparison["diffuse_only"].items():
        for exposure in ("direct_sun","weaker_sun","stronger_sun"):
            current = comparison[exposure][key]
            assert all(current[field]==diffuse[field] for field in keys+("nlos","supported"))
            if current["pass_both"]=="True":
                assert diffuse["pass_both"]=="True" and current["nlos"]=="True"
    result = {}
    summary = read(study,"optics/glare_optical_summary.csv")
    for exposure,group in comparison.items():
        passing = [row for row in group.values() if row["pass_both"]=="True"]
        runs_with_window = len({row["seed"] for row in passing})
        model = next(row for row in summary if row["mode"]=="active" and row["tiles"]=="4096" and row["exposure"]==exposure)
        assert runs_with_window==int(model["joint_pass_runs"]) and len(passing)==int(model["joint_pass_ticks"])
        result[exposure] = dict(passing_runs=runs_with_window,passing_ticks=len(passing),
                                common_support_passes=sum((r["seed"],r["time_s"]) in smaller_support for r in passing),
                                hop_ranges_m={key:[min(float(r[key]) for r in passing),
                                                   max(float(r[key]) for r in passing)] for key in keys})
    return result


def check_packets(study,test_seeds):
    raw = read(study,"controller/heldout_packets.csv")
    logs = read(study,"controller/heldout_counters.csv")
    summary = read(study,"controller/heldout_summary.csv")
    labels = defaultdict(set)
    cohorts,counts = defaultdict(list),defaultdict(list)

    def setting(row):
        return row.get("exposure","direct_sun"),row.get("operating_point","medium")

    for row in raw:
        key = (*setting(row),row["method"])
        labels[key].add((row["seed"],row["release_s"]))
        cohorts[key].append(row)
    for row in logs:
        key = (*setting(row),row["method"])
        counts[key].append(row)
    assert {int(row["seed"]) for row in logs}==test_seeds
    for row in summary:
        key = (*setting(row),row["method"])
        packets,stats = cohorts[key],counts[key]
        primary = labels[(*setting(row),"physical")]
        assert len(packets)==len(labels[key])==int(row["packets"]) and labels[key]==primary
        assert len(stats)==len(test_seeds) and sum(int(item["scheduled_pilots"]) for item in stats)==len(test_seeds)*15
        for column in ("joint_expected","joint_on_time"):
            assert isclose(mean(float(r[column]) for r in packets), float(row[column]),abs_tol=1e-12)
        cost = sum(float(r["panel_cost"]) for r in stats)/sum(int(r["steps"]) for r in stats)
        assert isclose(cost,float(row["mean_panel_cost"]),abs_tol=1e-12)
    return dict(heldout_seeds=len(test_seeds),primary_packets=len(labels["direct_sun","medium","physical"]),
                summary_recomputed=len(summary),pilot_opportunities_per_policy=len(test_seeds)*15)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    parser.add_argument("confirmation",type=Path)
    args = parser.parse_args()
    original,new = seeds(args.study),seeds(args.confirmation)
    assert sum(len(group) for group in original.values())==len(set.union(*original.values()))==136
    assert len(new["test"])==64 and not new["test"] & set.union(*original.values())
    result = {}
    for name,study,test in (("original",args.study,original["test"]),("confirmation",args.confirmation,new["test"])):
        result[name] = dict(optics=check_optics(study,test),controller=check_packets(study,test))
    text = json.dumps(result,indent=2)+"\n"
    (args.study/"verification.json").write_text(text,encoding="utf-8")
    print("Recomputed both studies from saved light traces, packet releases and command counters.",flush=True)


if __name__=="__main__":
    main()
