"""Repeat the primary results on fresh drives against a finer-tuned conventional rule."""

import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path

from threadpoolctl import threadpool_limits

from .glare_control import COSTS, MASKED, PILOT_RIDGE, Policy, cost_interval, execute, indices_for
from .glare_estimates import make_replay
from .study_controller import AgeWeightedPilot
from .study_traffic import write_rows
from sumo_poc import residual_benchmark as benchmark, validate


TIMES = (.125,.2,.25,.35,.5,.75,1.5,3.,8.)
MARGINS = tuple(index/20 for index in range(-40,-15))


def refine(validation, config, prior):
    oracles = indices_for(validation,config)
    candidates = [Policy("refined_conventional","solar")]
    for view in ("solar","trend_half","trend_full"):
        candidates.extend(Policy("refined_conventional",view,AgeWeightedPilot(tau),tau) for tau in TIMES)
    # Preserve the type and guard band of the original validation selection.
    original_tau = float(prior["tau_s"])
    base = Policy("refined_conventional",prior["view"],AgeWeightedPilot(original_tau) if original_tau else None,original_tau)
    candidates.append(base)
    rows = []
    for index,candidate in enumerate(candidates):
        for margin in (MARGINS if index<len(candidates)-1 else (float(prior["margin"]),)):
            summary,_,_ = execute(validation,candidate,candidate.predictor,margin,config,oracles)
            rows.append(dict(id=index,view=candidate.view,tau_s=candidate.tau,margin=margin,**summary))
    best = max((r for r in rows if r["mean_panel_cost"]<=COSTS["medium"]),
               key=lambda r:(r["joint_expected"],-r["mean_panel_cost"]))
    return candidates[best["id"]],best,rows,replace(base,method="original_conventional")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prior",type=Path)
    parser.add_argument("confirmation",type=Path)
    args = parser.parse_args()
    directory = args.prior/"controller"
    prior_run = json.loads((directory/"run.json").read_text(encoding="utf-8"))
    with (directory/"validation_selections.csv").open(encoding="utf-8",newline="") as stream:
        medium = {row["method"]:row for row in csv.DictReader(stream) if row["operating_point"]=="medium"}
    config = validate.solver_config(64)
    out = args.confirmation/"controller"
    out.mkdir(exist_ok=False)
    with threadpool_limits(limits=1):
        train = make_replay(args.prior,"train",1.,config)
        fitted = validate.fitted(train.estimates["solar"])
        validation = make_replay(args.prior,"validation",1.,config)
        prior = medium[prior_run["conventional_references"]["medium"]]
        refined,chosen,rows,original = refine(validation,config,prior)
        write_rows(out/"conventional_refinement_grid.csv",rows)
        (out/"refined_selection.json").write_text(json.dumps(chosen,indent=2)+"\n",encoding="utf-8")
        print("Saved the refined conventional choice. Starting the new test drives.",flush=True)
        held = make_replay(args.confirmation,"test",1.,config)
        earlier_seeds = json.loads((args.prior/"traffic_manifest.json").read_text(encoding="utf-8"))["splits"]
        assert not {e.seed for e in held.episodes} & {s for group in earlier_seeds.values() for s in group}
        policies = [(original,float(prior["margin"])),(refined,chosen["margin"])]
        policies.extend((Policy(name,"solar",fitted[name]),float(medium[name]["margin"])) for name in (PILOT_RIDGE,MASKED))
        oracles = indices_for(held,config)
        totals,packets,counts = [],[],[]
        for policy,margin in policies:
            cached = benchmark.cache_models({policy.method:policy.predictor},held.estimates[policy.view])[policy.method]
            summary,p,c = execute(held,policy,cached,margin,config,oracles)
            totals.append(dict(method=policy.method,view=policy.view,tau_s=policy.tau,margin=margin,**summary))
            packets.extend(p)
            counts.extend(c)
        changes = []
        for reference in ("original_conventional","refined_conventional",MASKED):
            delivery = validate.paired_interval(packets,PILOT_RIDGE,reference)
            sampled = validate.paired_interval(packets,PILOT_RIDGE,reference,stochastic=True)
            cost = cost_interval(counts,PILOT_RIDGE,reference)
            changes.append(dict(reference=reference,**delivery,**cost,sampled_delta=sampled["delta"],
                                sampled_lower=sampled["lower"],sampled_upper=sampled["upper"],
                                simultaneous_improvement=delivery["lower"]>0 and cost["cost_upper"]<0))
        for name,records in (("heldout_summary",totals),("heldout_packets",packets),
                             ("heldout_counters",counts),("heldout_paired_comparisons",changes)):
            write_rows(out/f"{name}.csv",records)
        print(f"Finished confirmation on {len(held.episodes)} new drives.",flush=True)


if __name__=="__main__":
    main()
