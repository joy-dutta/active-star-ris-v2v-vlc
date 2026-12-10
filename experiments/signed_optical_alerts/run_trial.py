"""Local standards-mapped STAR-RIS packet replay. No publication side effects."""

from collections import Counter
from pathlib import Path
import argparse
import csv
import json
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))

from threadpoolctl import threadpool_limits

from sumo_poc import residual_benchmark as benchmark, validate
from sumo_poc.compact_signalized.glare_control import MARGINS as DAY_MARGINS
from sumo_poc.compact_signalized.study_controller import AgeWeightedPilot
from sumo_poc.compact_signalized.study_resource_match import MARGINS as MOTION_MARGINS

from radio import feedback_pair
from trial_data import apply_radio_feedback, load_drives
from trial_score import FrameBank, Policy, cluster_difference, run_policy, summary
from trial_wire import Wire


CAPS = {"motion": 0.14758414981036663, "primary": .22}
DAY_EXPOSURES = (("direct_sun", 1.), ("diffuse_only", 0.),
                 ("weaker_sun", .5), ("stronger_sun", 1.5))
METHODS = ("conventional", "physical", "physical_no_pilot")


def save_csv(path, rows):
    rows = list(rows)
    keys = dict.fromkeys(k for row in rows for k in row)
    if not keys:
        return
    with path.open("w", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def save_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def choose_settings(dataset, validation, fitted, config, frames, scale):
    """Select each method within the published validation resource allowance."""
    if dataset == "motion":
        taus = (.125, .25, .5, .75, 1.5, 3.)
        margins = tuple(sorted(set(MOTION_MARGINS + DAY_MARGINS)))
    else:
        taus = (.125, .2, .25, .35, .5, .75, 1.5, 3., 8.)
        margins = tuple(sorted(set(DAY_MARGINS + tuple(x / 20 for x in range(-40, -15)))))
    # Use a coarse sweep for pilot age and the full margin grid in the final
    # pass. All scores and selection use validation only.
    grid = []
    tau_screen = tuple(sorted(set(DAY_MARGINS + (-1.2,))))
    caches = {}

    def try_margin(method, predictor, margin, tau):
        key = method, tau
        if key not in caches:
            caches[key] = benchmark.cache_models({method: predictor},
                                                  [d.estimates for d in validation])[method]
        policy = Policy(method, caches[key], margin, tau)
        pp, cc = run_policy(validation, policy, config, frames, snr_scale=scale)
        grid.append(dict(method=method, margin=margin, tau=tau, **summary(pp, cc)))

    def criterion(row):
        return row["expected_header_ideal"], -row["mean_panel_cost"]

    def choose(method):
        rows = [r for r in grid if r["method"] == method and r["mean_panel_cost"] <= CAPS[dataset] + 1e-12]
        if not rows:
            raise ValueError(f"No validation setting for {method} inside {CAPS[dataset]}")
        return max(rows, key=criterion)

    for tau in taus:
        for margin in tau_screen:
            try_margin("conventional", AgeWeightedPilot(tau), margin, tau)
    tau = choose("conventional")["tau"]
    for margin in margins:
        if margin not in tau_screen:
            try_margin("conventional", AgeWeightedPilot(tau), margin, tau)
        try_margin("physical", fitted["physical"], margin, None)
        try_margin("physical_no_pilot", fitted["physical_no_pilot"], margin, None)
    return {method: choose(method) for method in METHODS}, grid


def policies_for(dataset, selected, fitted, *, mode):
    if mode == "validation_matched":
        return [Policy(m, AgeWeightedPilot(selected[m]["tau"]) if m == "conventional" else fitted[m],
                       selected[m]["margin"], selected[m]["tau"]) for m in METHODS]
    if dataset == "motion":
        tau, guard, ridge = .75, -1.2, -1.2
    elif dataset == "primary":
        tau, guard, ridge = .25, -1.4, -.65
    else:
        tau, guard, ridge = .5, -1.2, -.65
    return [Policy("conventional", AgeWeightedPilot(tau), guard, tau),
            Policy("physical", fitted["physical"], ridge)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traffic", type=Path, default=ROOT / "runs" / "signed_alert_inputs",
                        help="Directory extracted from data/signalized_corner/replay_inputs.zip")
    parser.add_argument("--schema", type=Path, default=ROOT / "runs" / "1609.2-2022_downloads.zip",
                        help="Official IEEE 1609.2-2022 code component archive")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--load", default="reference", choices=("reference", "loaded"))
    parser.add_argument("--chip-scale-db", type=float, default=0.)
    parser.add_argument("--suite", default="all", choices=("all", "motion", "daylight"))
    parser.add_argument("--direct-only", action="store_true", help="Restrict the daylight sensitivity to direct sun")
    parser.add_argument("--fixed-only", action="store_true", help="Run the released conventional settings only")
    parser.add_argument("--wire-timing", type=Path, help="Reuse a locally measured wire timing profile")
    parser.add_argument("--read-settings", type=Path, help="Read validation selections from a completed reference run")
    parser.add_argument("--fit-load", choices=("reference", "loaded"), help="Choose the RF condition used for training")
    args = parser.parse_args()
    for name in ("motion", "daylight", "confirmation"):
        if not (args.traffic / name / "traffic_index.csv").is_file():
            parser.error("Extract data/signalized_corner/replay_inputs.zip to --traffic first")
    if not args.schema.is_file():
        parser.error("Download the official IEEE 1609.2-2022 archive and pass --schema")
    started = time.perf_counter()
    args.output.mkdir(parents=True, exist_ok=False)
    config = validate.solver_config(64)
    wire = Wire(json.loads(args.wire_timing.read_text(encoding="utf-8")) if args.wire_timing else None,
                schema=args.schema)
    frames = FrameBank(wire)
    radio_log, overview, pairs = [], [], []
    scale = 10 ** (args.chip_scale_db / 10)

    def data(suite, split, exposure, sun):
        counts = Counter()
        load = (args.fit_load or args.load) if split == "train" else args.load
        drives = [
            apply_radio_feedback(d, wire, feedback_pair, load=load, counters=counts)
            for d in load_drives(args.traffic, suite, split, sun, config)
        ]
        if not drives:
            raise ValueError(f"No archived drives for {suite}/{split}")
        radio_log.append(dict(suite=suite, split=split, exposure=exposure, load=load, drives=len(drives), **counts))
        return drives

    def perform(suite, exposure, test, selections, fitted):
        modes = ("published_settings",) if args.fixed_only else ("published_settings", "validation_matched")
        for mode in modes:
            packets, runs = {}, {}
            for policy in policies_for(suite, selections, fitted, mode=mode):
                p, c = run_policy(test, policy, config, frames, sampled=True, snr_scale=scale)
                packets[policy.name], runs[policy.name] = p, c
                save_csv(args.output / f"{suite}_{exposure}_{mode}_{policy.name}_packets.csv", p)
                save_csv(args.output / f"{suite}_{exposure}_{mode}_{policy.name}_counts.csv", c)
            group_names = ("all",) + tuple(sorted({d.episode.scenario for d in test})) if suite == "motion" else ("all",)
            for scene in group_names:
                pp = {m: [r for r in p if scene == "all" or r["scenario"] == scene] for m, p in packets.items()}
                cc = {m: [r for r in c if scene == "all" or r["scenario"] == scene] for m, c in runs.items()}
                for p in policies_for(suite, selections, fitted, mode=mode):
                    overview.append(dict(suite=suite, exposure=exposure, scene=scene, mode=mode, method=p.name,
                                         tau=p.tau, margin=p.margin, **summary(pp[p.name], cc[p.name])))
                for other in sorted(packets.keys() - {"physical"}):
                    n = len(pp[other])
                    for metric in ("joint_verified", "expected_header_ideal", "cost_sum"):
                        counter = metric == "cost_sum"
                        rows = cc if counter else pp
                        delta, lower, upper = cluster_difference(rows["physical"], rows[other], metric, counter=counter)
                        pairs.append(dict(suite=suite, exposure=exposure, scene=scene, mode=mode, reference=other,
                                          metric="mean_panel_cost" if counter else metric, messages=n,
                                          ridge_minus_reference=delta, lower95=lower, upper95=upper))
            save_csv(args.output / "summary.csv", overview)
            save_csv(args.output / "paired_intervals.csv", pairs)
            save_csv(args.output / "radio_feedback.csv", radio_log)
            ref, ridge = [r for r in overview if (r["suite"], r["exposure"], r["mode"], r["scene"]) ==
                          (suite, exposure, mode, "all") and r["method"] in ("conventional", "physical")]
            print(f"{suite}/{exposure}/{mode}: {ref['both_verified']}/{ref['packets']} -> "
                  f"{ridge['both_verified']}/{ridge['packets']} (sampled authenticated delivery)", flush=True)

    meta = dict(load=args.load, fit_load=args.fit_load or args.load, chip_scale_db=args.chip_scale_db,
                fixed_validation_selection_source=str(args.read_settings) if args.read_settings else None,
                max_normalized_tiles=config.max_elements,
                max_gain=config.max_gain, command_cost_cap=benchmark.CAP, validation_mean_cost_limit=CAPS,
                tick_s=validate.DT, max_age_s=wire.feedback_ttl_s, sign_s=wire.sign_seconds,
                verify_s=wire.verify_seconds, command_delay_s=benchmark.DELAY*validate.DT,
                probe_period_s=benchmark.CADENCE*validate.DT, probe_airtime_s=validate.PILOT_AIRTIME,
                message_deadline_s=validate.DEADLINE, optical_chip_rate=wire.chip_rate,
                released_commit="7efdcfa299fb76b396f0c9c96ab6163d4d21eaa8",
                daylight_exposures=["direct_sun"] if args.direct_only else [key for key, _ in DAY_EXPOSURES],
                scoped_radio="Local packet-level IEEE 802.11p profile model; see radio documentation",
                wire=wire.metadata())
    save_json(args.output / "run.json", meta)
    with threadpool_limits(limits=1):
        suites = ("motion", "primary") if args.suite == "all" else ("motion",) if args.suite == "motion" else ("primary",)
        for suite in suites:
            exposure = "outdoor" if suite == "motion" else "direct_sun"
            sun = 0. if suite == "motion" else 1.
            train = data(suite, "train", exposure, sun)
            fitted = validate.fitted([d.estimates for d in train])
            selected = {}
            if args.read_settings and not args.fixed_only:
                selected = json.loads((args.read_settings / f"{suite}_selected.json").read_text(encoding="utf-8"))
                save_json(args.output / f"{suite}_selected.json", selected)
            elif not args.fixed_only:
                val = data(suite, "validation", exposure, sun)
                assert not {d.episode.seed for d in train} & {d.episode.seed for d in val}
                selected, grid = choose_settings(suite, val, fitted, config, frames, scale)
                save_csv(args.output / f"{suite}_validation_grid.csv", grid)
                save_json(args.output / f"{suite}_selected.json", selected)
                print(f"{suite}: locked validation choices before test scoring.", flush=True)
            exposures = (("outdoor", 0.),) if suite == "motion" else DAY_EXPOSURES[:1] if args.direct_only else DAY_EXPOSURES
            for test_exposure, sunlight in exposures:
                test = data(suite, "test", test_exposure, sunlight)
                assert not {d.episode.seed for d in train} & {d.episode.seed for d in test}
                perform(suite, test_exposure, test, selected, fitted)
            if suite == "primary":
                fresh = data("confirmation", "test", "direct_sun", 1.)
                assert not {d.episode.seed for d in fresh} & {d.episode.seed for d in test + train}
                perform("confirmation", "direct_sun", fresh, selected, fitted)
    meta["elapsed_seconds"] = time.perf_counter() - started
    meta["wire"] = wire.metadata()
    save_json(args.output / "run.json", meta)


if __name__ == "__main__":
    main()
