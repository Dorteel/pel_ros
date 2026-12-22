"""Run the centralized reproduction matrix without replacing historical results.

smoke: five entries per dataset/graph; recorded: historical 600/150 VG samples;
full: all currently reconstructed entries (not the lost 2024 benchmark).
Offline cache replay is the default. --live explicitly permits new requests.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

RESEARCH = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=['smoke', 'recorded', 'full'], default='smoke')
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--config', type=Path,
                        default=RESEARCH / 'experiments/configurations/reproduction.json')
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    output = args.output_dir or RESEARCH / 'runs' / args.profile
    failures = []
    for run in config['runs']:
        command = [sys.executable, str(RESEARCH / 'experiments/run_mapping_experiment.py'),
                   '--dataset', run['dataset'], '--kg', run['kg'],
                   '--result-limit', str(config['result_limit']), '--seed', str(config['seed']),
                   '--output-dir', str(output)]
        if not args.live:
            command.append('--offline')
        if args.profile == 'smoke':
            command.extend(['--first-entries', '5'])
        if args.profile in ('smoke', 'recorded'):
            for key in ('max_entries', 'subset_size'):
                if key in run:
                    command.extend(['--' + key.replace('_', '-'), str(run[key])])
        print('Running', run['dataset'], run['kg'], flush=True)
        status = subprocess.run(command).returncode
        if status:
            failures.append({'dataset': run['dataset'], 'kg': run['kg'], 'exit_code': status})
    output.mkdir(parents=True, exist_ok=True)
    (output / 'execution.json').write_text(json.dumps({
        'profile': args.profile, 'live': args.live, 'configuration': config,
        'failures': failures}, indent=2) + '\n')
    if failures:
        print('Incomplete runs:', failures, file=sys.stderr)
        raise SystemExit(2)


if __name__ == '__main__':
    main()
