"""Reconcile counts and distances against the saved SUMO and optical/controller rows."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from math import isclose
from pathlib import Path
from statistics import mean, median
from xml.etree import ElementTree as ET


def read(study, filename):
    with (study/filename).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def verify_traffic(study):
    traffic = read(study,"traffic_index.csv")
    groups = Counter(row["split"] for row in traffic)
    assert groups == {"train":96, "validation":48, "test":96}
    seeds = {split: {row["seed"] for row in traffic if row["split"]==split} for split in groups}
    assert len(set.union(*seeds.values())) == sum(map(len,seeds.values())) == 80
    assert set(Counter(row["seed"] for row in traffic).values()) == {3}
    for row in traffic:
        fcd = study/row["fcd"]
        assert not fcd.with_name("sumo.log").read_text(encoding="utf-8").strip()
        vehicles = defaultdict(set)
        for car in ET.parse(fcd).iter("vehicle"):
            vehicles[car.attrib["id"]].add(car.attrib["lane"])
        assert "S_out_0" in vehicles["r"] and "E_out_0" in vehicles["tx"], row
        assert ("S_out_1" if row["case"]=="straight" else "E_out_0") in vehicles["t"], row
        assert ("bus" in vehicles) == (row["case"]=="bus"), row
    return {"episodes":dict(groups), "seeds":{key:len(values) for key,values in seeds.items()},
            "trajectories_completed_expected_routes":len(traffic), "sumo_warning_logs":0}


def verify_optical(study):
    poses = read(study,"optics/optical_timeseries.csv")
    passing = defaultdict(list)
    assert len({(row["seed"],row["case"],row["time_s"]) for row in poses}) == len(poses) == 7200
    for row in read(study,"optics/optical_summary.csv"):
        case = [r for r in poses if r["case"]==row["case"]]
        passes = [r for r in case if r[f'pass_{row["mode"]}_{row["tiles"]}']=="True"]
        assert len(passes) == int(row["passes"])
        assert len({r["seed"] for r in passes}) == int(row["episodes_joint_pass"])
        assert all(r["both_direct_paths_blocked"]=="True" for r in passes)
        if row["mode"]=="active" and row["tiles"]=="4096":
            passing[row["case"]] = passes
    bus = read(study,"optics/paired_bus.csv")
    assert len(bus)==32 and all(r["matched_pose_ticks"]=="75" and r["changed_pose_ticks"]=="0" for r in bus)
    lost_b = sum(int(r["bus_blocks_b_when_turn_passes"]) for r in bus)
    assert lost_b==sum(int(r["a_still_passes"]) for r in bus)
    fields = {"C_to_panel_m":"tx_hop_m", "panel_to_A_m":"r_hop_m", "panel_to_B_m":"t_hop_m",
              "required_modulated_w_sr_per_headlamp":"active_joint_4096"}
    ranges = {case:{label:[fn(float(r[key]) for r in values) for fn in (min,median,max)]
                    for label,key in fields.items()} for case,values in passing.items()}
    allocation = read(study,"mount_and_allocation/allocation_choices.csv")
    assert {(r["seed"],r["case"],r["time_s"]) for r in allocation} == {
        (r["seed"],r["case"],r["time_s"]) for rows in passing.values() for r in rows}
    exact = [float(r["normalized_exact_cost"]) for r in allocation]
    fixed = [float(r["normalized_fixed_max_gain_cost"]) for r in allocation]
    assert all(a <= b+1e-12 for a,b in zip(exact,fixed,strict=True))
    return {"scored_time_steps_all_poses":len(poses), "paired_bus_matched_steps":2400,
            "B_occluded_while_A_still_feasible_steps":lost_b,
            "runs_with_joint_recovery":sum(bool(r["first_joint_recovery_s"]) for r in bus),
            "ranges_on_passing_poses_min_median_max":ranges,
            "exact_allocation":dict(steps=len(exact), exact_mean_cost=mean(exact), fixed_mean_cost=mean(fixed),
                                    cheaper_steps=sum(a<b-1e-12 for a,b in zip(exact,fixed,strict=True)),
                                    mean_cost_relative_reduction=1-mean(exact)/mean(fixed))}


def verify_packets(study, folder, name, grouped):
    packets = read(study,f"{folder}/heldout_packets.csv")
    all_rows = read(study,f"{folder}/{name}")
    deliveries, membership = defaultdict(list), defaultdict(set)
    for row in packets:
        key = (row.get("budget_anchor","main"),row["method"])
        deliveries[key].append(row)
        membership[key].add((row["seed"],row["scenario"],row["release_s"]))
    assert len(set(map(frozenset,membership.values())))==1
    for row in all_rows:
        if not grouped and (row["variant"],row["group_type"])!=("validation_selected","all"):
            continue
        group = deliveries[row.get("budget_anchor","main"),row["method"]]
        assert int(row["packets"])==len(group)==848
        for metric in ("joint_expected","joint_on_time"):
            assert isclose(float(row[metric]), mean(float(p[metric]) for p in group),abs_tol=1e-12)
        assert int(row["scheduled_pilots"])==1440
    return {"identical_packet_releases_per_comparator":848,"evaluated_policy_settings":len(deliveries),
            "pilot_opportunities_per_comparator":1440}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args = parser.parse_args()
    results = {"traffic":verify_traffic(args.study),"optical":verify_optical(args.study),
               "normalized_packets":verify_packets(args.study,"controller_normalized","heldout_packet_summary.csv",False),
               "cost_matched_packets":verify_packets(args.study,"controller_cost_matched","heldout_summary.csv",True)}
    report = json.dumps(results,indent=2)+"\n"
    (args.study/"verification.json").write_text(report,encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()
