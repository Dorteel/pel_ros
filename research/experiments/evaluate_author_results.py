"""Recalculate the published VG table from authors' recorded per-entry flags.

No endpoint, NLTK corpus or private source checkout is required. These flags
cannot reconstruct complete rankings or confirm source-code runtime behavior.
"""
import argparse
import csv
import gzip
import json
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[1]
QUERY_NAMES = {'simple': 'S', 'simplewLinks': 'S_links', 'label': 'L', 'labelwLinks': 'L_links'}


def evaluate(path, paper):
    with gzip.open(path, 'rt', newline='') as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError('empty author result file')
    cells = {}
    for column in rows[0]:
        if not column.endswith(('hit@1', 'hit@3', 'hit@5')):
            continue
        kg, query, process, metric = column.split('-')
        values = [row[column].lower() for row in rows]
        if set(values) - {'true', 'false', ''}:
            raise ValueError(f'{column}: invalid measurement')
        missing = values.count('')
        values = [value for value in values if value != '']
        if not values:
            raise ValueError(f'{column}: no observations')
        hits = values.count('true')
        condition = QUERY_NAMES[query] + '|' + ('fc+fd' if process == 'fd' else process)
        expected = paper['visual_genome'][condition][kg][{'hit@1': 0, 'hit@3': 1, 'hit@5': 2}[metric]]
        cells[column] = {'hits': hits, 'n': len(values), 'missing': missing, 'value': hits / len(values),
                         'published': expected, 'matches_rounded': round(hits / len(values), 2) == expected}
    monotonicity_violations = []
    for row in rows:
        for query in QUERY_NAMES:
            for kg in ('wikidata', 'dbpedia', 'yago'):
                for process in ('fq', 'fc', 'fd'):
                    prefix = f'{kg}-{query}-{process}'
                    if any(row[f'{prefix}-hit@{k}'] == '' for k in (1, 3, 5)):
                        continue
                    values = [row[f'{prefix}-hit@{k}'].lower() == 'true' for k in (1, 3, 5)]
                    if values != sorted(values):
                        monotonicity_violations.append({'label': row['name'], 'condition': prefix})
    return {'kind': 'recomputed author measurement aggregates', 'entries': len(rows),
            'incomplete_cells': sum(c['missing'] > 0 for c in cells.values()),
            'metric_cells': len(cells), 'rounded_matches': sum(c['matches_rounded'] for c in cells.values()),
            'per_entry_monotonicity_violations': monotonicity_violations, 'cells': cells}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=RESEARCH / 'experiments/results/author/visual_genome_hits.csv.gz')
    parser.add_argument('--output', type=Path, default=RESEARCH / 'runs/author_table_audit.json')
    args = parser.parse_args()
    paper = json.loads((RESEARCH / 'experiments/paper_table1.json').read_text())
    report = evaluate(args.input, paper)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(f"{report['entries']} entries; {report['rounded_matches']}/{report['metric_cells']} published cells match")
    print(f"{report['incomplete_cells']} metric cells have missing author observations")
    print(f"{len(report['per_entry_monotonicity_violations'])} entry-level hit@k monotonicity violations")
    if report['metric_cells'] != 108 or report['rounded_matches'] != 108:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
