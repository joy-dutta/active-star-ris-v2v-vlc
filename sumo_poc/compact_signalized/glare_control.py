"""Compare fixed and learned local link corrections on the fourth SUMO case."""

import argparse
from collections import defaultdict
from dataclasses import dataclass
import json
from pathlib import Path

from threadpoolctl import threadpool_limits

from .glare_estimates import make_replay
from .glare_replay import EXPOSURES
from .study_controller import AgeWeightedPilot, errors
from .study_traffic import write_rows
from sumo_poc import residual_benchmark as benchmark, validate


COSTS = {"low":.18,"medium":.22,"high":.26}
MARGINS = (-3.,-2.7,-2.4,-2.2,-2.,-1.85,-1.7,-1.55,-1.4,-1.25,-1.1,
           -.95,-.8,-.65,-.5,-.35,-.2,0.,.2,.4)
TAUS = (.25,.75,1.5,3.,8.)
PILOT_RIDGE = "physical"
MASKED = "physical_no_pilot"
CONVENTIONAL = ("solar_geometry","solar_pilot","solar_trend")


@dataclass(frozen=True)
class Policy:
    method: str
    view: str
    predictor: object = None
    tau: float = 0.


def candidates(fitted):
    choices = [Policy("geometry","raw"),Policy("solar_geometry","solar")]
    for method,view in (("pilot","raw"),("solar_pilot","solar"),
                        ("solar_trend","trend_half"),("solar_trend","trend_full")):
        choices.extend(Policy(method,view,AgeWeightedPilot(tau),tau) for tau in TAUS)
    choices.extend(Policy(name,"solar",model) for name,model in fitted.items() if name not in ("nominal","pilot"))
    return choices


def indices_for(replay,config):
    return [[validate.choose(row.truth,config,benchmark.CAP) for row in episode.samples]
            for episode in replay.episodes]


def execute(replay, policy, predictor, margin, config, oracles):
    packets, counts = [],[]
    for episode,estimates,oracle in zip(replay.episodes,replay.estimates[policy.view],oracles,strict=True):
        p,c = validate.score(episode,estimates,predictor,policy.method,margin,benchmark.DELAY,
                             benchmark.CADENCE,config,benchmark.CAP,oracle)
        packets.extend(p)
        counts.append(c)
    return validate.group_report(packets,counts),packets,counts


def make_grid(replay, policies, config):
    result = []
    oracles = indices_for(replay,config)
    for i,policy in enumerate(policies):
        predictor = benchmark.cache_models({policy.method:policy.predictor},
                                           replay.estimates[policy.view])[policy.method]
        for margin in MARGINS:
            summary, _, _ = execute(replay,policy,predictor,margin,config,oracles)
            result.append(dict(candidate=i,method=policy.method,view=policy.view,tau_s=policy.tau,margin=margin,**summary))
        if (i+1)%6==0:
            print(f"Validated {i+1} of {len(policies)} estimator configurations.",flush=True)
    return result


def select_points(grid):
    points = []
    references = {}
    for budget,limit in COSTS.items():
        group = []
        for method in dict.fromkeys(row["method"] for row in grid):
            eligible = [row for row in grid if row["method"]==method and row["mean_panel_cost"]<=limit]
            best = max(eligible,key=lambda row:(row["joint_expected"],-row["mean_panel_cost"]))
            group.append(dict(operating_point=budget,validation_cost_limit=limit,**best))
        references[budget] = max((row for row in group if row["method"] in CONVENTIONAL),
                                  key=lambda row:(row["joint_expected"],-row["mean_panel_cost"]))
        points.extend(group)
    base = references["medium"]
    target = base["joint_expected"]
    qualifying = [row for row in grid if row["method"] == PILOT_RIDGE and row["joint_expected"]>=target]
    if qualifying:
        chosen = min(qualifying,key=lambda row:(row["mean_panel_cost"],-row["joint_expected"]))
        points.append(dict(operating_point="cost_saving",validation_cost_limit=base["mean_panel_cost"],**chosen))
        points.append({**base,"operating_point":"cost_saving"})
        references["cost_saving"] = base
    return points,references


def cost_interval(counts,left,right):
    by_seed = defaultdict(dict)
    for row in counts:
        if row["method"] in (left,right):
            by_seed[row["seed"]][row["method"]] = (row["panel_cost"],row["steps"])
    paired = []
    for group in by_seed.values():
        a,n = group[left]
        b,m = group[right]
        assert n==m
        paired.append((a-b,n))
    rng = validate.seeded("glare_cost_comparison",left,right)
    draws = []
    for _ in range(4000):
        pick = rng.choices(paired,k=len(paired))
        draws.append(sum(delta for delta,_ in pick)/sum(n for _,n in pick))
    draws.sort()
    return dict(cost_delta=sum(delta for delta,_ in paired)/sum(n for _,n in paired),
                cost_lower=draws[99],cost_upper=draws[3899])


def window_groups(replay,packets):
    entry = {}
    for row in replay.light_records:
        if row["B_variance_ratio"]>=1.25:
            entry.setdefault(row["seed"],row["time_s"])
    groups = defaultdict(list)
    for packet in packets:
        time = entry.get(packet["seed"])
        if time is not None:
            window = "shade_exit" if abs(packet["release_s"]-time)<=.5+1e-9 else "other_releases"
        else:
            window = "no_25pct_transition"
        groups[window,packet["method"]].append(packet)
    return [dict(window=window,method=method,packets=len(group),runs=len({p["seed"] for p in group}),
                 joint_expected=sum(p["joint_expected"] for p in group)/len(group))
            for (window,method),group in groups.items()]


def heldout(study, policies, points, references, config, out):
    totals, packets, counts, comparisons, calibrations, windows = [],[],[],[],[],[]
    for exposure,scale in EXPOSURES.items():
        replay = make_replay(study,"test",scale,config)
        oracles = indices_for(replay,config)
        write_rows(out/f"{exposure}_receiver_light.csv",replay.light_records)
        selected = defaultdict(list)
        for point in points:
            if exposure=="direct_sun" or point["operating_point"] in ("medium","cost_saving"):
                selected[point["operating_point"]].append(point)
        for operating,entries in selected.items():
            pp,cc = [],[]
            for point in entries:
                policy = policies[point["candidate"]]
                estimates = replay.estimates[policy.view]
                mapping = benchmark.cache_models({policy.method:policy.predictor},estimates)
                predictor = mapping[policy.method]
                result,p,c = execute(replay,policy,predictor,point["margin"],config,oracles)
                pp.extend(p)
                cc.extend(c)
                totals.append(dict(exposure=exposure,operating_point=operating,method=policy.method,
                                   view=policy.view,tau_s=policy.tau,margin=point["margin"],**result))
                if operating=="medium" and exposure=="direct_sun":
                    calibrations.extend(errors(mapping,(replay.episodes,estimates)))
            ids = defaultdict(set)
            for p in pp:
                ids[p["method"]].add((p["seed"],p["release_s"]))
            assert len(set(map(frozenset,ids.values())))==1
            for other in ids:
                if other==PILOT_RIDGE:
                    continue
                delta = validate.paired_interval(pp,PILOT_RIDGE,other)
                sampled = validate.paired_interval(pp,PILOT_RIDGE,other,stochastic=True)
                differences = cost_interval(cc,PILOT_RIDGE,other)
                comparisons.append(dict(exposure=exposure,operating_point=operating,reference=other,
                                        validation_best_conventional=other==references[operating]["method"],
                                        **delta,sampled_delta=sampled["delta"],sampled_lower=sampled["lower"],
                                        sampled_upper=sampled["upper"],**differences,
                                        simultaneous_improvement=delta["lower"]>0 and differences["cost_upper"]<0))
            if operating=="medium" and exposure=="direct_sun":
                windows=window_groups(replay,pp)
            packets.extend(dict(exposure=exposure,operating_point=operating,**p) for p in pp)
            counts.extend(dict(exposure=exposure,operating_point=operating,**c) for c in cc)
        print(f"Completed held-out packet replays for {exposure}.",flush=True)
    for name,records in (("heldout_summary",totals),("heldout_packets",packets),("heldout_counters",counts),
                         ("heldout_paired_comparisons",comparisons),("holdout_calibration_errors",calibrations),
                         ("shade_transition_diagnostic",windows)):
        write_rows(out/f"{name}.csv",records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    args = parser.parse_args()
    out = args.study/"controller"
    out.mkdir(exist_ok=False)
    config = validate.solver_config(64)
    with threadpool_limits(limits=1):
        train = make_replay(args.study,"train",EXPOSURES["direct_sun"],config)
        val = make_replay(args.study,"validation",EXPOSURES["direct_sun"],config)
        fitted, grid_nn, epochs, n_train, n_val = benchmark.fit_models(
            (train.episodes,train.estimates["solar"]),(val.episodes,val.estimates["solar"]))
        write_rows(out/"validation_model_fits.csv",grid_nn)
        write_rows(out/"validation_neural_history.csv",epochs)
        policies = candidates(fitted)
        grid = make_grid(val,policies,config)
        write_rows(out/"validation_grid.csv",grid)
        points,references = select_points(grid)
        write_rows(out/"validation_selections.csv",points)
        nobs = dict(training_episodes=len(train.episodes), validation_episodes=len(val.episodes),
                    train_labelled_links=n_train,validation_eligible_labelled_links=n_val,
                    validation_cost_caps=COSTS,margin_grid=list(MARGINS),pilot_tau_grid_s=list(TAUS),
                    conventional_references={key:row["method"] for key,row in references.items()},
                    unit_budget=config.max_elements,gain_cap=config.max_gain,command_cost_cap=benchmark.CAP,
                    deadline_s=validate.DEADLINE,pilot_period_s=benchmark.CADENCE*validate.DT,
                    command_delay_s=benchmark.DELAY*validate.DT)
        (out/"run.json").write_text(json.dumps(nobs,indent=2)+"\n",encoding="utf-8")
        print("Saved validation choices before the holdout replay.",flush=True)
        heldout(args.study,policies,points,references,config,out)


if __name__=="__main__":
    main()
