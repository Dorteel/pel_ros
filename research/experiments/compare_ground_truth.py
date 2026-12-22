"""Isolate truth-curation effects while holding historical predictions fixed.

Pair COCO by its unique label and VG by identical (label, synset) entries. Full stored top-ten lists suffice
for hit@1/3/5; no conclusion is drawn about unseen tail candidates. This is a
sensitivity experiment on the reconstructed method, not author-code replay.
"""
import json
from pathlib import Path
import sys

RESEARCH = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RESEARCH))
from pel.evaluation import first_hit_rank, normalise_iri


def main():
    report = {}
    for dataset in ('coco', 'visual_genome'):
        author = json.loads((RESEARCH / 'data/author_ground_truth' / f'{dataset}.json').read_text())['entries']
        key = (lambda e: e['label']) if dataset == 'coco' else (lambda e: (e['label'], e['synset']))
        author_by_key = {key(e): e for e in author}
        if len(author_by_key) != len(author):
            raise ValueError('author entry keys are not unique')
        report[dataset] = {}
        for kg in ('wikidata', 'dbpedia', 'yago'):
            run = json.loads((RESEARCH / 'experiments/results/reproduction' / f'{dataset}_{kg}.json').read_text())
            paired = [(r, author_by_key[key(r)]) for r in run['records']
                      if key(r) in author_by_key]
            changed = [r['label'] for r, e in paired
                       if {normalise_iri(i) for i in r['ground_truth']} !=
                          {normalise_iri(i) for i in e['ground_truth'][kg]}]
            cells = {}
            for condition in paired[0][0]['top']:
                current = [first_hit_rank(r['top'][condition], set(r['ground_truth'])) for r, _ in paired]
                original = [first_hit_rank(r['top'][condition], set(e['ground_truth'][kg])) for r, e in paired]
                cells[condition] = {f'hit@{k}': {
                    'reconstructed_truth': sum(rank is not None and rank <= k for rank in current) / len(paired),
                    'author_truth': sum(rank is not None and rank <= k for rank in original) / len(paired)}
                    for k in (1, 3, 5)}
            report[dataset][kg] = {'matching_rule': 'label' if dataset == 'coco' else 'label_and_synset',
                                    'paired_entries': len(paired), 'historical_entries': run['entries'],
                                    'truth_set_changes': len(changed), 'changed_labels': changed, 'metrics': cells}
    output = RESEARCH / 'experiments/results/author/truth_sensitivity.json'
    output.write_text(json.dumps(report, indent=2) + '\n')
    for dataset, graphs in report.items():
        for kg, result in graphs.items():
            print(dataset, kg, result['paired_entries'], 'paired,', result['truth_set_changes'], 'truth sets differ')


if __name__ == '__main__':
    main()
