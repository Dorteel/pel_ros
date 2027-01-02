"""Evaluate saved candidate rankings without contacting a knowledge graph."""

import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

K_VALUES = (1, 3, 5)


def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def frozen_entries(run: Path, dataset: dict) -> list[dict]:
    source = (run / dataset["snapshot"]).read_bytes()
    if hashlib.sha256(source).hexdigest() != dataset["sha256"]:
        raise ValueError(f"Dataset hash differs: {dataset['name']}")
    entries = json.loads(source)["entries"]
    if len(entries) != dataset["total_entries"]:
        raise ValueError(f"Dataset size differs: {dataset['name']}")
    selected = dataset["selected_entries"]
    if not 0 < selected <= len(entries):
        raise ValueError(f"Invalid dataset selection: {dataset['name']}")
    return entries[:selected]


def evaluate(run: Path) -> list[dict]:
    manifest = read_json(run / "manifest.json")
    datasets = {
        metadata["name"]: frozen_entries(run, metadata)
        for metadata in manifest["datasets"]
    }
    dataset_hashes = {metadata["name"]: metadata["sha256"] for metadata in manifest["datasets"]}
    graphs = {graph["name"]: graph for graph in manifest["graphs"]}
    conditions = manifest["conditions"]
    if len(set(conditions)) != len(conditions):
        raise ValueError("Duplicate experimental conditions.")
    rows = {}
    seen = set()
    for dataset_name, entries in datasets.items():
        for graph_name, graph in graphs.items():
            n = len(entries)
            missing = sum(not entry["ground_truth"][graph_name] for entry in entries)
            for condition in conditions:
                rows[dataset_name, graph_name, condition] = {
                    "run": run.name,
                    "dataset": dataset_name,
                    "dataset_sha256": dataset_hashes[dataset_name],
                    "graph": graph_name,
                    "endpoint": graph["endpoint"],
                    "query_style": graph.get("query_style", manifest.get("query_style", "")),
                    "parent_selection": graph.get("parent_selection", "historical_or_unspecified"),
                    "snapshot_version": (manifest.get("local_snapshot") or {}).get("snapshot_version", "live"),
                    "condition": condition,
                    "n": n,
                    "ground_truth_available": n - missing,
                    "missing_ground_truth": missing,
                    "completed": 0,
                    "failed": 0,
                    **{f"observed_hits_{k}": 0 for k in K_VALUES},
                }

    planned = sum(row["n"] for row in rows.values())
    if planned != manifest["planned_rankings"]:
        raise ValueError("Planned ranking count differs from manifest.")

    # Runs can still be active. Read a fixed byte prefix; an uncommitted final
    # line is pending, not a miss or an error. Every complete row is validated.
    path = run / "rankings.jsonl"
    if path.exists():
        with path.open("rb") as stream:
            data = stream.read(path.stat().st_size)
        lines = data.splitlines(keepends=True)
        for line in lines:
            if not line.endswith(b"\n"):
                continue
            record = json.loads(line)
            group = (record["dataset"], record["graph"], record["condition"])
            index = record["entry_index"]
            if group not in rows or not 0 <= index < rows[group]["n"]:
                raise ValueError(f"Unexpected ranking key: {group}, {index}")
            key = (*group, index)
            if key in seen:
                raise ValueError(f"Duplicate ranking: {key}")
            seen.add(key)
            entry = datasets[record["dataset"]][index]
            if record["label"] != entry["label"] or record["synset"] != entry["synset"]:
                raise ValueError(f"Ranking does not match frozen entry: {key}")
            row = rows[group]
            if record["status"] == "failed":
                if record["ranking"] is not None:
                    raise ValueError(f"Failed ranking is not null: {key}")
                row["failed"] += 1
                continue
            if record["status"] != "ok" or not isinstance(record["ranking"], list):
                raise ValueError(f"Invalid ranking state: {key}")
            ranked_iris = [candidate["iri"] for candidate in record["ranking"]]
            if len(set(ranked_iris)) != len(ranked_iris):
                raise ValueError(f"Duplicate candidate IRI: {key}")
            truth = set(entry["ground_truth"][record["graph"]])
            row["completed"] += 1
            for k in K_VALUES:
                row[f"observed_hits_{k}"] += int(bool(truth.intersection(ranked_iris[:k])))

    for row in rows.values():
        n = row["n"]
        row["pending"] = n - row["completed"] - row["failed"]
        row["coverage"] = row["completed"] / n
        complete = row["completed"] == n
        row["status"] = "complete" if complete else "incomplete" if row["failed"] else "pending"
        for k in K_VALUES:
            # Do not publish a full-dataset metric when acquisition is missing.
            row[f"hit_at_{k}"] = row[f"observed_hits_{k}"] / n if complete else None
        hits = [row[f"observed_hits_{k}"] for k in K_VALUES]
        if hits != sorted(hits):
            raise ValueError("Hit counts are not monotone.")
    return list(rows.values())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--dataset", choices=("coco", "visual_genome"))
    parser.add_argument("--output", type=Path, help="New CSV path; otherwise print CSV")
    args = parser.parse_args(argv)
    rows = evaluate(args.run_dir.resolve())
    if args.dataset:
        rows = [row for row in rows if row["dataset"] == args.dataset]
    if not rows:
        parser.error("No matching dataset.")
    def write_csv(output):
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8", newline="") as output:
            write_csv(output)
    else:
        write_csv(sys.stdout)


if __name__ == "__main__":
    main()
