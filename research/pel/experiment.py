"""The label-level experiment of paper Sec. 5, independent of CLI and storage.

Scientific objective → selected ground-truth entries → mapping conditions →
ranked entities → first correct rank. Entries, not unique strings, define the
metric denominator; two senses with the same label share predictions but
retain separate ground truth. Sampling is a technical adaptation (D2).
"""
from __future__ import annotations

from collections import Counter

from .evaluation import first_hit_rank
from .knowledge_graphs import QUERY_TYPES
from .mapping import PROCESSES, map_labels
from .sampling import select_entries

STORED_TOP_K = 10




def evaluate_predictions(entries, rankings, graph_name):
    """Keep complete first-hit ranks and counts, plus an inspectable top ten.

    Truncation affects only the stored display ranking, never evaluation.
    Empty ground truth and empty predictions both count as misses (I8).
    """
    records = []
    for entry in entries:
        truth = set(entry["ground_truth"][graph_name])
        per_condition = rankings[entry["label"]]
        records.append({
            "label": entry["label"], "synset": entry["synset"], "ground_truth": sorted(truth),
            "first_hit_rank": {name: first_hit_rank(ranking, truth)
                               for name, ranking in per_condition.items()},
            "returned": {name: len(ranking) for name, ranking in per_condition.items()},
            "top": {name: ranking[:STORED_TOP_K] for name, ranking in per_condition.items()},
        })
    return records


def reproduce_experiment(entries, access, progress=None):
    """Execute all Table 1 conditions on a supplied graph-access interface.

    Access may be live, cached, or a test double. Query failures remain visible
    in the result and mark it incomplete; callers must not certify such runs.
    This orchestration changes no selection or disambiguation equations.
    """
    entries = select_entries(entries)
    labels = sorted({entry["label"] for entry in entries})
    conditions = [(query, process) for query in QUERY_TYPES for process in PROCESSES]
    rankings = map_labels(labels, access, conditions, progress=progress)
    records = evaluate_predictions(entries, rankings, access.kg.name)
    failures = dict(Counter(reason for _, reason in access.failures))
    return {"entries": len(records), "unique_labels": len(labels),
            "failed_queries": failures, "complete": not failures, "records": records}
