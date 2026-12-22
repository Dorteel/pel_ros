"""Audit all six stored baseline runs and optionally compare an exact replay."""
import argparse
import json
from pathlib import Path
import sys

RESEARCH = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RESEARCH))
from pel.result_integrity import validate_run
from pel.provenance import execution_metadata


def audit(results_dir, reference_dir=None):
    report = {'runs': {}, 'errors': []}
    inputs = []
    for dataset in ('coco', 'visual_genome'):
        truth_path = RESEARCH / 'data' / 'ground_truth' / f'{dataset}.json'
        truth = json.loads(truth_path.read_text())['entries']
        inputs.append(truth_path)
        for kg in ('wikidata', 'dbpedia', 'yago'):
            path = results_dir / f'{dataset}_{kg}.json'
            if not path.exists():
                report['errors'].append(f'missing {path.name}')
                continue
            if path.resolve().is_relative_to(RESEARCH.parent):
                inputs.append(path.resolve())
            run = json.loads(path.read_text())
            errors = validate_run(run, truth)
            if (run['dataset'], run['knowledge_graph']) != (dataset, kg):
                errors.append('filename and run identity disagree')
            if reference_dir is not None:
                reference = json.loads((reference_dir / path.name).read_text())
                # Exact records include every first-hit rank, candidate count and top ten.
                if run['records'] != reference['records']:
                    errors.append('records differ from historical reference')
            report['runs'][path.stem] = {'entries': run['entries'], 'errors': errors}
            report['errors'].extend(f'{path.stem}: {error}' for error in errors)
            # Custom output paths may lie outside the repository; metadata uses input truth.
    report['metadata'] = execution_metadata(RESEARCH.parent, inputs)
    report['valid'] = not report['errors']
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results-dir', type=Path,
                        default=RESEARCH / 'experiments/results/reproduction')
    parser.add_argument('--reference-dir', type=Path)
    parser.add_argument('--output', type=Path, default=RESEARCH / 'runs/audit.json')
    args = parser.parse_args()
    report = audit(args.results_dir, args.reference_dir)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    for name, result in report['runs'].items():
        print(f"{name}: {result['entries']} entries, {len(result['errors'])} errors")
    print(f"audit {'PASS' if report['valid'] else 'FAIL'}: {args.output}")
    if not report['valid']:
        for error in report['errors'][:20]:
            print(error, file=sys.stderr)
        raise SystemExit(1)


if __name__ == '__main__':
    main()
