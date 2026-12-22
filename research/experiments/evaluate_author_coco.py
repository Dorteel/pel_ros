"""Audit the recovered legacy COCO query-only measurements against Table 1.

This older artifact reports k=1,5,10, so only 24 fq cells are comparable.
It must not be presented as the full published COCO experiment.
"""
import csv
import gzip
import json
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[1]


def main():
    root = RESEARCH / 'experiments/results/author'
    with gzip.open(root / 'coco_query_only_legacy.csv.gz', 'rt') as handle:
        rows = list(csv.DictReader(handle))
    paper = json.loads((RESEARCH / 'experiments/paper_table1.json').read_text())['coco']
    queries = {'naive': 'S', 'naivelinkout': 'S_links', 'label': 'L', 'labellinkout': 'L_links'}
    cells = {}
    for column in rows[0]:
        if not column.endswith(('-hit@1-id', '-hit@5-id')):
            continue
        query, kg, metric, _ = column.split('-')
        values = [row[column].lower() for row in rows]
        if set(values) - {'true', 'false'}:
            raise ValueError(f'{column}: missing or invalid flag')
        hits = values.count('true')
        expected = paper[queries[query] + '|fq'][kg][0 if metric == 'hit@1' else 2]
        cells[column] = {'n': len(values), 'hits': hits, 'value': hits / len(values),
                         'published': expected, 'matches': round(hits / len(values), 2) == expected}
    report = {'kind': 'legacy query-only author artifact; incomplete Table 1 coverage',
              'source_commit': 'b57cba56cec75a7f2416ee9e4a91fa3170c38821',
              'source_path': 'descriptors/results.csv', 'entries': len(rows),
              'comparable_cells': len(cells), 'rounded_matches': sum(c['matches'] for c in cells.values()),
              'cells': cells}
    output = RESEARCH / 'runs/author_coco_audit.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + '\n')
    print(f"COCO legacy: {report['rounded_matches']}/{report['comparable_cells']} comparable cells match; full COCO table NOT reproduced")


if __name__ == '__main__':
    main()
