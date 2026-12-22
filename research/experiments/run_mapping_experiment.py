"""Run the paper's mapping experiment (Sec. 5) for one dataset and one target graph.

For every label, every query type (S, S_links, L, L_links) and every process
(f_q, f_c, f_c+f_d) the ranked entity list is computed, compared with the
ground truth and stored.  All SPARQL responses are cached in
research/data/cache/, so the script is restartable; re-run it until it reports
0 transient failures.

Usage:
    python research/experiments/run_mapping_experiment.py --dataset coco --kg wikidata
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import sys
import time
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RESEARCH))

from pel.experiment import reproduce_experiment, select_entries  # noqa: E402
from nltk.corpus import wordnet                              # noqa: E402
from pel.provenance import execution_metadata                     # noqa: E402
from pel.knowledge_graphs import KNOWLEDGE_GRAPHS  # noqa: E402
from pel.mapping import (DEFAULT_RESULT_LIMIT, KnowledgeGraphAccess)  # noqa: E402
from pel.sparql_client import CachedSparqlClient               # noqa: E402


def load_entries(dataset: str, max_entries: int | None = None, seed: int = 0,
                 subset_size: int | None = None, first_entries: int | None = None) -> list[dict]:
    """Ground-truth entries; optionally a seeded simple random sample of them
    (the same sample for every knowledge graph and every method), and
    optionally a seeded random subset of that sample (for an endpoint that is
    too slow for the whole sample; the subset is nested in the sample)."""
    path = RESEARCH / "data" / "ground_truth" / f"{dataset}.json"
    entries = json.loads(path.read_text())["entries"]
    return select_entries(entries, max_entries, seed, subset_size, first_entries)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--dataset", required=True, choices=["coco", "visual_genome"])
    parser.add_argument("--kg", required=True, choices=sorted(KNOWLEDGE_GRAPHS))
    parser.add_argument("--result-limit", type=int, default=DEFAULT_RESULT_LIMIT)
    parser.add_argument("--max-entries", type=int, default=None,
                        help="evaluate a seeded random sample of this many entries")
    parser.add_argument("--seed", type=int, default=0, help="seed of the entry sample")
    parser.add_argument("--subset-size", type=int, default=None,
                        help="evaluate only a seeded random subset of the sample")
    parser.add_argument("--first-entries", type=int, help="verification only: prefix of configured sample")
    parser.add_argument("--label-case", choices=["as_is", "capitalize"], default=None,
                        help="override the graph's label casing (sensitivity analysis)")
    parser.add_argument("--offline", action="store_true", help="use cached responses only")
    parser.add_argument("--output-dir", default=str(RESEARCH / "runs" / "mapping"))
    parser.add_argument("--cache-dir", type=Path, default=RESEARCH / "data" / "cache")
    args = parser.parse_args()

    if args.result_limit <= 0:
        parser.error("--result-limit must be positive")
    kg = KNOWLEDGE_GRAPHS[args.kg]
    if args.label_case:
        kg = dataclasses.replace(kg, label_case=args.label_case)
    client = CachedSparqlClient(args.cache_dir / f"{kg.name}.sqlite",
                                offline=args.offline)
    access = KnowledgeGraphAccess(kg, client, args.result_limit)
    entries = load_entries(args.dataset, args.max_entries, args.seed, args.subset_size, args.first_entries)
    started = time.monotonic()
    result = reproduce_experiment(entries, access, progress=lambda done, total: print(
        f"[{args.dataset}/{kg.name}] {done}/{total} labels, {time.monotonic() - started:.0f}s, "
        f"{len(access.failures)} failed queries", flush=True))
    metadata = execution_metadata(RESEARCH.parent, [
        RESEARCH / "data" / "ground_truth" / f"{args.dataset}.json"])
    metadata.update({"mode": "cached_replay" if args.offline else "live_with_cache",
                     "elapsed_seconds": time.monotonic() - started,
                     "scoring_wordnet_version": wordnet.get_version()})
    output = {"dataset": args.dataset, "knowledge_graph": kg.name, "endpoint": kg.endpoint,
              "result_limit": args.result_limit, "max_entries": args.max_entries,
              "seed": args.seed, "subset_size": args.subset_size, "first_entries": args.first_entries, "label_case": kg.label_case,
              "metadata": metadata, **result}
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"{args.dataset}_{kg.name}.json"
    temporary = out_path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(output, ensure_ascii=False))
    temporary.replace(out_path)
    print(f"wrote {out_path}; failed queries: {result['failed_queries'] or 'none'}")
    if not result["complete"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
