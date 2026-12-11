"""Check the released simulation inputs and results using the standard library."""

from collections import defaultdict
import csv
from hashlib import file_digest
import json
import math
from xml.etree import ElementTree as ET
from zipfile import Path as ArchivePath, ZipFile


def read_csv(path):
    with path.open(newline='', encoding='utf-8') as stream:
        yield from csv.DictReader(stream)


def check(condition, message):
    if not condition:
        raise ValueError(message)


def verify_hashes(root):
    lines = (root / 'CHECKSUMS.sha256').read_text(encoding='ascii').splitlines()
    for record in lines:
        digest, name = record.split('  ', 1)
        with (root / name).open('rb') as stream:
            actual = file_digest(stream, 'sha256').hexdigest()
        check(actual == digest, f'Checksum mismatch for {name}')
    print(f'Checked {len(lines)} archived inputs, data tables and figures')


def verify_design(results):
    design = results / 'analytical_design'
    counts = list(read_csv(design / 'closed_form_counts.csv'))
    check(len(counts) == 504 and all(r['closed_form_count'] == r['numerical_count'] for r in counts),
          'Closed-form counts do not match the saved numerical counts')
    eq = json.loads((design / 'equation_checks.json').read_text(encoding='utf-8'))
    check(eq['eq30_reference_count_matches'] == 504 and eq['eq39_exhaustive_integer_action_cases'] == 120,
          'Analytical check counts differ from the reference')

    settings = defaultdict(dict)
    for row in read_csv(design / 'shared_budget.csv'):
        key = tuple(row[k] for k in ('budget', 'r_distance_m', 't_distance_m', 'r_target_mbps', 't_target_mbps'))
        settings[key][row['controller']] = row
    for group in settings.values():
        exact = group['joint_active_optimum']
        active = [row for name, row in group.items()
                  if name.startswith('fixed_active_') and row['feasible'] == 'True']
        if active:
            check(exact['feasible'] == 'True' and all(float(exact['cost']) <= float(row['cost']) + 1e-12
                                                     for row in active),
                  'A fixed-gain policy beats the exact design on the same feasible targets')
    print(f'Checked 504 sizing records and {len(settings)} shared-aperture configurations')


def verify_headlamp(results):
    folder = results / 'headlamp_checks'
    samples = defaultdict(list)
    for row in read_csv(folder / 'heldout_angles.csv'):
        samples[row['percentile'], row['model']].append(
            float(row['predicted_relative_dB']) - float(row['actual_relative_dB']))
    for row in read_csv(folder / 'fit_summary.csv'):
        if row['subset'] == 'all_heldout':
            errors = samples[row['percentile'], row['model']]
            rmse = math.sqrt(math.fsum(e * e for e in errors) / len(errors))
            check(len(errors) == int(row['samples']) and math.isclose(rmse, float(row['rmse_db']), rel_tol=1e-10),
                  'Held-out headlamp fit differs from its recorded samples')
    print('Checked headlamp fit errors against the held-out angular records')


def verify_figure_paths(figure, study_network):
    figure_net = ET.parse(figure / 'corner.net.xml').getroot()
    study_net = ET.fromstring(study_network['corner.net.xml'])
    figure_signals = ET.parse(figure / 'signals.add.xml').getroot()
    study_signals = ET.fromstring(study_network['signals.add.xml'])

    for edge in ('N_in', 'N_out', 'S_in', 'S_out'):
        check(len(figure_net.findall(f"./edge[@id='{edge}']/lane")) == 2,
              f'The figure needs two lanes on {edge}')
    for edge in ('N_in', 'S_out', 'W_in', 'E_out'):
        path = f"./edge[@id='{edge}']"
        check(ET.tostring(figure_net.find(path)) == ET.tostring(study_net.find(path)),
              f'The figure changed a traveled edge: {edge}')

    def movement(net, signals, entry, lane, exit_edge):
        link = net.find(f"./connection[@from='{entry}'][@fromLane='{lane}'][@to='{exit_edge}']")
        signal_index = int(link.attrib['linkIndex'])
        program = signals.find("./tlLogic[@id='J'][@programID='protected']")
        phase_timing = [(phase.attrib['duration'], phase.attrib['state'][signal_index])
                        for phase in program.findall('phase')]
        centerlines = []
        while via := link.get('via'):
            centerlines.append(net.find(f".//lane[@id='{via}']").attrib['shape'])
            internal_edge, internal_lane = via.rsplit('_', 1)
            link = net.find(f"./connection[@from='{internal_edge}'][@fromLane='{internal_lane}'][@to='{exit_edge}']")
        return link.attrib['toLane'], centerlines, program.attrib['offset'], phase_timing

    for route in (('N_in', 0, 'S_out'), ('N_in', 1, 'S_out'), ('N_in', 1, 'E_out'),
                  ('W_in', 0, 'E_out')):
        check(movement(figure_net, figure_signals, *route) == movement(study_net, study_signals, *route),
              f'The figure changed the centerline or signal timing for {route}')


def verify_signalized(root, results):
    from sumo_poc.compact_signalized import glare_verify, study_verify
    from sumo_poc.compact_signalized.reproduction import (
        CONFIRMATION_TABLES, DAYLIGHT_TABLES, MOTION_TABLES,
    )

    data = root / 'data/signalized_corner'
    figure = root / 'data/figure_replays'
    setup = json.loads((data / 'study_setup.json').read_text(encoding='utf-8'))
    replay_groups = (('motion', 'motion_seeds', 3), ('daylight', 'daylight_seeds', 1),
                     ('confirmation', 'confirmation_seeds', 1))
    splits = {}
    study_network = {}
    with ZipFile(data / 'replay_inputs.zip') as archive:
        seeds_seen = set()
        for label, group, cases in replay_groups:
            replay = ArchivePath(archive) / label
            seeds = glare_verify.seeds(replay)
            wanted = {part: set(range(start, end+1)) for part, (start, end) in setup[group].items()}
            check(seeds == wanted, f'Seed splits differ from the setup for {label}')
            label_seeds = set.union(*seeds.values())
            check(len(label_seeds) == sum(map(len, seeds.values())) and not label_seeds & seeds_seen,
                  f'Traffic seed splits overlap in {label}')
            seeds_seen.update(label_seeds)
            splits[label] = seeds
            rows = list(read_csv(replay / 'traffic_index.csv'))
            check(len(rows) == cases * len(label_seeds) and
                  len({(r['seed'], r['case']) for r in rows}) == len(rows),
                  f'Seeded replay index differs for {label}')
            for row in rows:
                path = replay / row['fcd']
                check(int(row['seed']) in seeds[row['split']] and path.is_file(),
                      f'Missing or misplaced trajectory {path}')
            for filename in ('corner.net.xml', 'signals.add.xml'):
                actual = (replay / 'network' / filename).read_bytes()
                check(actual == study_network.setdefault(filename, actual),
                      f'{label} uses a different study network or signal program')
    verify_figure_paths(figure, study_network)

    motion = results / 'signalized_corner'
    motion_checks = json.loads((motion / 'verification.json').read_text(encoding='utf-8'))
    with ZipFile(motion / 'raw_records.zip') as archive:
        raw = ArchivePath(archive)
        for path, table, _ in MOTION_TABLES:
            check(archive.read(path) == (motion / table).read_bytes(), f'Motion table differs from archive: {table}')
        check(study_verify.verify_optical(raw) == motion_checks['optical'],
              'Compact optical and allocation records differ from the saved summary')
        for key, folder, filename, grouped in (
            ('normalized_packets', 'controller_normalized', 'heldout_packet_summary.csv', False),
            ('cost_matched_packets', 'controller_cost_matched', 'heldout_summary.csv', True),
        ):
            check(study_verify.verify_packets(raw, folder, filename, grouped) == motion_checks[key],
                  f'Unexpected packet counts in {folder}')

    daylight = results / 'daylight_turn'
    daylight_checks = json.loads((daylight / 'verification.json').read_text(encoding='utf-8'))
    with ZipFile(daylight / 'raw_records.zip') as archive:
        root_records = ArchivePath(archive)
        runs = (('primary', 'daylight', 'original', DAYLIGHT_TABLES),
                ('confirmation', 'confirmation', 'confirmation', CONFIRMATION_TABLES))
        for name, label, key, tables in runs:
            for path, table, _ in tables:
                check(archive.read(f'{name}/{path}') == (daylight / table).read_bytes(),
                      f'Daylight table differs from archive: {table}')
            raw = root_records / name
            test_seeds = splits[label]['test']
            outcomes = dict(optics=glare_verify.check_optics(raw, test_seeds),
                            controller=glare_verify.check_packets(raw, test_seeds))
            check(outcomes == daylight_checks[key], f'{name} results differ from the saved summary')
    print('Checked the four-lane figure paths, 440 seeded traffic traces and current optical and packet records')


def verify(root):
    verify_hashes(root)
    results = root / 'results'
    verify_design(results)
    verify_headlamp(results)
    verify_signalized(root, results)
    from results.optical_replies.directions.verify_results import verify as verify_optical_direction
    from results.optical_replies.verify_results import verify as verify_optical_replies
    from results.signalized_corner.wider_panel.verify_results import verify as verify_wider_panel
    from results.signed_optical_alerts.verify_trial import verify as verify_signed_alerts
    verify_optical_direction(results / 'optical_replies' / 'directions')
    verify_optical_replies(results / 'optical_replies' / 'results')
    verify_wider_panel(results / 'signalized_corner' / 'wider_panel')
    for run in ('reference_motion', 'reference_daylight', 'loaded_daylight', 'lower_chip_snr'):
        verify_signed_alerts(results / 'signed_optical_alerts' / run)
