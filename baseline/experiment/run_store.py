"""Save experiment inputs, outputs and provenance in a new run directory."""

import json
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

from algorithm.query_client import QueryFailure


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


class RunStore:
    def __init__(self, directory: Path, datasets, configuration: dict):
        self.directory = directory
        self.directory.mkdir(parents=True, exist_ok=False)
        self.rankings_path = self.directory / "rankings.jsonl"
        self.rankings_path.touch(exist_ok=False)
        dataset_directory = self.directory / "datasets"
        dataset_directory.mkdir()
        for dataset in datasets:
            (dataset_directory / f"{dataset.name}.json").write_bytes(
                dataset.source_bytes
            )

        self.manifest = {
            **configuration,
            "datasets": [dataset.metadata() for dataset in datasets],
            "started_at": utc_now(),
            "status": "running",
            "completed_rankings": 0,
            "failed_rankings": 0,
        }
        self.current = None
        self.checkpoint_records = {}
        self.groups = [
            {
                "dataset": dataset.name,
                "graph": graph["name"],
                "planned": len(dataset.entries) * len(configuration["conditions"]),
                "completed": 0,
                "failed": 0,
            }
            for dataset in datasets
            for graph in configuration["graphs"]
        ]
        self._write_manifest()
        self._write_progress()

    def _write_json(self, filename: str, data: dict):
        temporary = self.directory / (filename + ".tmp")
        temporary.write_text(
            json.dumps(data, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        temporary.replace(self.directory / filename)

    def _write_manifest(self):
        self._write_json("manifest.json", self.manifest)

    def _write_progress(self):
        self._write_json("progress.json", {
            "status": self.manifest["status"],
            "updated_at": utc_now(),
            "completed_rankings": self.manifest["completed_rankings"],
            "failed_rankings": self.manifest["failed_rankings"],
            "current": self.current,
            "groups": self.groups,
        })

    def import_rankings(self, records: list[dict]):
        """Seed a new run with verified completed rankings from a checkpoint."""
        from experiment.checkpoint import ranking_key

        if self.manifest["completed_rankings"] or self.rankings_path.stat().st_size:
            raise ValueError("Checkpoint can seed only a fresh run.")
        with self.rankings_path.open("a", encoding="utf-8") as file:
            for record in records:
                if record["status"] != "ok":
                    raise ValueError("Only successful rankings can seed a run.")
                file.write(json.dumps(record, ensure_ascii=False) + "\n")
                self.checkpoint_records[ranking_key(record)] = record
                for group in self.groups:
                    if (group["dataset"], group["graph"]) == (
                        record["dataset"], record["graph"]
                    ):
                        group["completed"] += 1
                        break
        self.manifest["completed_rankings"] = len(records)
        self._write_manifest()
        self._write_progress()

    def start_condition(self, dataset, graph, entry, condition):
        self.current = {
            "dataset": dataset.name,
            "graph": graph.name,
            "entry_index": entry.index,
            "label": entry.label,
            "condition": condition.name,
            "started_at": utc_now(),
        }
        self._write_progress()

    def _update_group(self, dataset, graph, key):
        for group in self.groups:
            if group["dataset"] == dataset.name and group["graph"] == graph.name:
                group[key] += 1
                break
        self.current = None
        self._write_progress()

    def _append(self, dataset, graph, entry, condition, result: dict):
        record = {
            "dataset": dataset.name,
            "graph": graph.name,
            "entry_index": entry.index,
            "label": entry.label,
            "synset": entry.synset,
            "condition": condition.name,
            **result,
        }
        with self.rankings_path.open("a", encoding="utf-8") as file:
            file.write(json.dumps(record, ensure_ascii=False) + "\n")

    def save_ranking(self, dataset, graph, entry, condition, ranking):
        self._append(dataset, graph, entry, condition, {
            "status": "ok",
            "ranking": [asdict(candidate) for candidate in ranking],
        })
        self.manifest["completed_rankings"] += 1
        self._update_group(dataset, graph, "completed")

    def save_failure(self, dataset, graph, entry, condition, error):
        self._append(dataset, graph, entry, condition, {
            "status": "failed",
            "ranking": None,
            "error_type": type(error).__name__,
            "error_kind": "query_failure" if isinstance(error, QueryFailure) else "unexpected_error",
            "query_record": getattr(error, "query_record", None),
            "query_error": getattr(error, "query_error", None),
            "error": str(error),
        })
        self.manifest["failed_rankings"] += 1
        self._update_group(dataset, graph, "failed")

    def finish(self, status: str):
        self.manifest["status"] = status
        self.manifest["finished_at"] = utc_now()
        self.current = None
        self._write_manifest()
        self._write_progress()
