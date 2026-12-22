"""Validate the evidence behind Table 1 before reporting its metrics.

These checks establish internal consistency, not correctness of hand-curated
truth or fidelity to the authors' unavailable graph snapshots. Ranks beyond
the stored top ten can only be bounded, not reconstructed from that prefix.
"""
from .evaluation import first_hit_rank
from .sampling import select_entries
from .knowledge_graphs import QUERY_TYPES
PROCESSES = ("fq", "fc", "fc+fd")


def validate_run(run, ground_truth=None):
    """Return actionable errors; never silently drop failed or invalid records."""
    errors = []
    records = run.get('records', [])
    if not records or run.get('entries') != len(records):
        errors.append('entry count is empty or disagrees with records')
    if run.get('failed_queries') or run.get('complete') is False:
        errors.append('run contains failed queries and is incomplete')
    if run.get('unique_labels') != len({r['label'] for r in records}):
        errors.append('unique label count disagrees with records')
    expected_conditions = {f'{q}|{p}' for q in QUERY_TYPES for p in PROCESSES}
    keys = [(r['label'], r['synset']) for r in records]
    if len(set(keys)) != len(keys):
        errors.append('duplicate evaluation entry')
    if ground_truth is not None:
        selected = select_entries(ground_truth, run.get('max_entries'), run.get('seed', 0),
                                  run.get('subset_size'), run.get('first_entries'))
        if keys != [(e['label'], e['synset']) for e in selected]:
            errors.append('entry sequence does not match configured sample')
        truth_by_key = {(e['label'], e['synset']): e['ground_truth'][run['knowledge_graph']]
                        for e in selected}
        for record in records:
            if set(record['ground_truth']) != set(truth_by_key.get(
                    (record['label'], record['synset']), [])):
                errors.append(f"{record['label']}: ground truth differs from input")
    for record in records:
        label = f"{record['label']}/{record['synset']}"
        if any(set(record.get(field, {})) != expected_conditions
               for field in ('first_hit_rank', 'returned', 'top')):
            errors.append(f'{label}: conditions do not match Table 1')
            continue
        for condition in sorted(expected_conditions):
            rank, count, top = (record[field][condition]
                                for field in ('first_hit_rank', 'returned', 'top'))
            prefix = f'{label}/{condition}'
            if type(count) is not int or count < 0:
                errors.append(f'{prefix}: invalid candidate count')
                continue
            if len(top) != min(10, count) or len(set(top)) != len(top):
                errors.append(f'{prefix}: truncated ranking length or uniqueness invalid')
            if rank is not None and (type(rank) is not int or not 1 <= rank <= count):
                errors.append(f'{prefix}: rank outside candidate pool')
                continue
            observed = first_hit_rank(top, set(record['ground_truth']))
            if observed is not None and rank != observed:
                errors.append(f'{prefix}: stored rank disagrees with top candidates')
            if observed is None and rank is not None and rank <= len(top):
                errors.append(f'{prefix}: claimed hit absent from top candidates')
            if rank is not None and not record['ground_truth']:
                errors.append(f'{prefix}: hit claimed for empty ground truth')
        for query in QUERY_TYPES:
            if record['returned'][f'{query}|fc'] != record['returned'][f'{query}|fc+fd']:
                errors.append(f'{label}/{query}: disambiguation changed pool size')
    return errors
