"""Published aggregates must remain traceable to recorded author observations."""
import importlib.util
import json
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('author_evaluation', RESEARCH / 'experiments/evaluate_author_results.py')
author_evaluation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(author_evaluation)


def test_author_visual_genome_reproduces_published_table_with_coverage_disclosed():
    report = author_evaluation.evaluate(RESEARCH / 'experiments/results/author/visual_genome_hits.csv.gz',
                                       json.loads((RESEARCH / 'experiments/paper_table1.json').read_text()))
    assert report['entries'] == 2399
    assert report['rounded_matches'] == report['metric_cells'] == 108
    assert report['incomplete_cells'] == 27
    assert not report['per_entry_monotonicity_violations']
    for name, cell in report['cells'].items():
        expected = 2399 if '-labelwLinks-' not in name else (60 if name.startswith('wikidata-')
                    and ('-fq-' in name or '-fc-' in name) else 59)
        assert cell['n'] == expected
        assert cell['n'] + cell['missing'] == 2399


def test_original_ground_truth_sizes_are_preserved():
    for dataset, expected in [('coco', 80), ('visual_genome', 2399)]:
        data = json.loads((RESEARCH / 'data/author_ground_truth' / f'{dataset}.json').read_text())
        assert len(data['entries']) == expected
        assert all(set(e['ground_truth']) == {'wikidata', 'dbpedia', 'yago'} for e in data['entries'])
