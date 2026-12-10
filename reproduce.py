"""Reproduce the simulations and checks for the signalized blind corner."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parent
PAPER_STAGES = ("sizing", "headlamp", "compact-signalized", "daylight")


def execute(module, *args):
    command = [sys.executable, '-m', f'sumo_poc.{module}', *map(str, args)]
    print(f'Running {module}', flush=True)
    subprocess.run(command, cwd=ROOT, check=True)


def verify_csv(actual, expected, keys, fields=None):
    import csv

    def read(path):
        with path.open(newline='', encoding='utf-8') as source:
            rows = list(csv.DictReader(source))
        indexed = {tuple(record[k] for k in keys): record for record in rows}
        if len(indexed) != len(rows):
            raise ValueError(f'Duplicate comparison keys in {path}')
        return indexed

    actual_rows, expected_rows = read(actual), read(expected)
    if actual_rows.keys() != expected_rows.keys():
        raise ValueError(f'Different rows in {actual.name}')
    for key, expected_row in expected_rows.items():
        for field in (expected_row if fields is None else fields):
            a, b = actual_rows[key][field], expected_row[field]
            if a == b:
                continue
            try:
                equal = math.isclose(float(a), float(b), rel_tol=1e-6, abs_tol=1e-8)
            except ValueError:
                equal = False
            if not equal:
                raise ValueError(f'{actual}: {key}, {field}: got {a}, expected {b}')
    print(f'Checked {len(actual_rows)} rows of {actual.name}', flush=True)


def sizing_checks(destination, reference):
    from sumo_poc.equation_checks import check
    from sumo_poc.paper_dimensioning import Reconstruction, static_experiment, write

    destination.mkdir()
    counts, choices, elementwise = static_experiment(Reconstruction())
    targets = ('r_distance_m', 't_distance_m', 'r_target_mbps', 't_target_mbps')
    for name, rows, key in (
        ('closed_form_counts.csv', counts,
         ('divergence_rad', 'receiver_distance_m', 'target_mbps', 'mode', 'gain')),
        ('shared_budget.csv', choices, ('budget', *targets, 'controller')),
        ('elementwise_check.csv', elementwise, targets),
    ):
        write(destination / name, rows)
        verify_csv(destination / name, reference / name, key)
    checks = check(counts)
    if checks != json.loads((reference / 'equation_checks.json').read_text(encoding='utf-8')):
        raise ValueError('Equation checks differ from the reference run')
    (destination / 'equation_checks.json').write_text(json.dumps(checks, indent=2) + '\n', encoding='utf-8')
    print('Checked the 120 exhaustive allocation cases', flush=True)


def headlamp_checks(destination, reference):
    from sumo_poc.optical_measurements import LampTable
    from sumo_poc.paper_dimensioning import write

    destination.mkdir()
    angles, errors = LampTable().validate_angles()
    for name, rows, key in (
        ('heldout_angles.csv', angles, ('percentile', 'azimuth_deg', 'elevation_deg', 'model')),
        ('fit_summary.csv', errors, ('percentile', 'model', 'subset')),
    ):
        write(destination / name, rows)
        verify_csv(destination / name, reference / name, key)


def run(stages, output, sumo_bin):
    from sumo_poc.compact_signalized.reproduction import compact, daylight

    reference = ROOT / 'results'
    binary = ['--sumo-bin', sumo_bin] if sumo_bin else []
    output.mkdir(parents=True, exist_ok=False)
    for stage in stages:
        destination = output / stage
        if stage == 'sizing':
            sizing_checks(destination, reference / 'analytical_design')
        elif stage == 'headlamp':
            headlamp_checks(destination, reference / 'headlamp_checks')
        elif stage == 'compact-signalized':
            compact(destination, reference / 'signalized_corner', binary, execute, verify_csv)
        elif stage == 'daylight':
            daylight(destination, reference / 'daylight_turn', binary, execute, verify_csv)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('verify', 'paper', *PAPER_STAGES))
    parser.add_argument('--output', type=Path, help='New directory for experiment outputs')
    parser.add_argument('--sumo-bin', type=Path, help='Directory containing the SUMO binary')
    args = parser.parse_args()
    if args.stage == 'verify':
        from verify_package import verify

        verify(ROOT)
    else:
        if args.output is None:
            parser.error('--output is required for experiment stages')
        stages = PAPER_STAGES if args.stage == 'paper' else (args.stage,)
        run(stages, args.output.resolve(), args.sumo_bin.resolve() if args.sumo_bin else None)


if __name__ == '__main__':
    main()
