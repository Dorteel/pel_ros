"""Scientific orchestration and evidence integrity, including failure paths."""
import copy
import json
from pathlib import Path

import pytest
from pel.experiment import evaluate_predictions, reproduce_experiment, select_entries
from pel.result_integrity import validate_run
from test_core import _FakeAccess


def test_sampling_is_repeatable_nested_and_preserves_input_order():
    entries = [{'label': str(i)} for i in range(100)]
    sample = select_entries(entries, 40, 0)
    nested = select_entries(entries, 40, 0, 10)
    assert sample == select_entries(entries, 40, 0)
    assert all(entry in sample for entry in nested)
    assert [int(e['label']) for e in nested] == sorted(int(e['label']) for e in nested)
    assert len(entries) == 100
    for invalid in (0, -1, True):
        with pytest.raises(ValueError):
            select_entries(entries, invalid)
    with pytest.raises(ValueError):
        select_entries([])


def experiment():
    access = _FakeAccess()
    access.failures = []
    entries = [{'label': 'orange', 'synset': sense, 'ground_truth': {'wikidata': [truth]}}
               for sense, truth in [('orange.n.01', 'fruit'), ('orange.n.02', 'city')]]
    result = reproduce_experiment(entries, access)
    return entries, access, {'dataset': 'coco', 'knowledge_graph': 'wikidata', **result}


def test_end_to_end_preserves_entry_denominator_and_all_conditions():
    entries, _, result = experiment()
    assert result['entries'] == 2 and result['unique_labels'] == 1
    assert result['records'][0]['first_hit_rank']['L_links|fc+fd'] == 1
    assert result['records'][1]['first_hit_rank']['L_links|fc+fd'] != 1
    assert validate_run(result, entries) == []


def test_failure_is_not_certified_as_a_valid_nil_prediction():
    entries, access, _ = experiment()
    access.failures = [('query', 'offline and query not in cache')]
    result = reproduce_experiment(entries, access)
    assert not result['complete']
    assert result['failed_queries'] == {'offline and query not in cache': 1}
    assert any('incomplete' in error for error in validate_run(result))


def test_evaluation_does_not_truncate_rank_before_scoring():
    entries = [{'label': 'x', 'synset': None, 'ground_truth': {'wikidata': ['correct']}}]
    record = evaluate_predictions(entries, {'x': {'L|fq': ['wrong'] * 11 + ['correct']}},
                                  'wikidata')[0]
    assert record['first_hit_rank']['L|fq'] == 12
    assert len(record['top']['L|fq']) == 10


@pytest.mark.parametrize('corruption', ['rank', 'pool', 'truth', 'duplicate', 'condition'])
def test_corruption_is_detected(corruption):
    entries, _, result = experiment()
    broken = copy.deepcopy(result)
    record = broken['records'][0]
    if corruption == 'rank':
        record['first_hit_rank']['L_links|fc+fd'] = 2
    elif corruption == 'pool':
        record['returned']['L_links|fc+fd'] = 0
    elif corruption == 'truth':
        record['ground_truth'] = ['unrelated']
    elif corruption == 'duplicate':
        broken['records'].append(record)
    else:
        del record['top']['L|fq']
    assert validate_run(broken, entries)


@pytest.mark.parametrize('dataset', ['coco', 'visual_genome'])
@pytest.mark.parametrize('kg', ['wikidata', 'dbpedia', 'yago'])
def test_historical_evidence_is_internally_consistent(dataset, kg):
    research = Path(__file__).resolve().parents[1]
    run = json.loads((research / 'experiments/results/reproduction' / f'{dataset}_{kg}.json').read_text())
    truth = json.loads((research / 'data/ground_truth' / f'{dataset}.json').read_text())['entries']
    assert validate_run(run, truth) == []


def test_smoke_prefix_stays_inside_the_configured_historical_sample():
    entries = [{'label': str(i)} for i in range(1965)]
    original = select_entries(entries, 600, 0, 150)
    smoke = select_entries(entries, 600, 0, 150, first_entries=5)
    assert smoke == original[:5]
    with pytest.raises(ValueError):
        select_entries(entries, first_entries=-1)
