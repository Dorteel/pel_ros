"""Recover a stopped experiment into a new, traceable continuation run."""

import hashlib
import json
from datetime import datetime, timedelta, timezone
from email.utils import parsedate_to_datetime
from pathlib import Path

from algorithm.query_client import QueryFailure, QueryStore
from experiment.dataset import Dataset


def ranking_key(record: dict) -> tuple:
    return (
        record["dataset"], record["graph"],
        record["entry_index"], record["condition"],
    )


class Checkpoint:
    def __init__(self, directory: Path, code_digests: dict, conditions=None, graphs=None, entry_limit=None):
        self.directory = directory.resolve()
        self.manifest = json.loads((self.directory / "manifest.json").read_text())
        if self.manifest["status"] not in ("incomplete", "failed", "interrupted"):
            raise ValueError("Only a stopped, incomplete run can be resumed.")
        if self.manifest["mode"] != "live":
            raise ValueError("Live checkpoints are supported; replay is already offline.")

        original_digests = self.manifest["source_sha256"]
        for path, digest in code_digests.items():
            historical_query = (
                self.manifest.get("query_style") == "historical"
                and path == "experiment/historical_queries.py"
            )
            if path.startswith("algorithm/") or path == "experiment/conditions.py" or historical_query:
                if original_digests.get(path) != digest:
                    raise ValueError(f"Algorithm changed since checkpoint: {path}")

        self.datasets = []
        self.original_datasets = []
        for metadata in self.manifest["datasets"]:
            path = self.directory / "datasets" / f"{metadata['name']}.json"
            dataset = Dataset(path, metadata["selected_entries"])
            if dataset.sha256 != metadata["sha256"]:
                raise ValueError(f"Checkpoint dataset changed: {dataset.name}")
            if len(dataset.entries) != metadata["selected_entries"]:
                raise ValueError(f"Checkpoint dataset length changed: {dataset.name}")
            self.original_datasets.append(dataset)
            if entry_limit is not None:
                if not metadata["selected_entries"] <= entry_limit <= dataset.total_entries:
                    raise ValueError("Extension must retain existing entries and fit the frozen dataset.")
                dataset = Dataset(path, entry_limit)
            self.datasets.append(dataset)

        original_graphs = self.manifest["graphs"]
        if graphs is not None and not set(graphs).issubset({g["name"] for g in original_graphs}):
            raise ValueError("A checkpoint can only retain existing graph endpoints.")
        self.graphs = [g for g in original_graphs if graphs is None or g["name"] in graphs]
        if not self.graphs:
            raise ValueError("At least one graph must be retained.")
        self.endpoints = {g["endpoint"] for g in self.graphs}

        original_conditions = self.manifest["conditions"]
        if conditions is not None and not set(conditions).issubset(original_conditions):
            raise ValueError("A checkpoint can only retain existing conditions.")
        self.conditions = [
            condition for condition in original_conditions
            if conditions is None or condition in conditions
        ]
        if not self.conditions:
            raise ValueError("At least one condition must be retained.")

        rankings = (self.directory / "rankings.jsonl").read_bytes()
        self.rankings_sha256 = hashlib.sha256(rankings).hexdigest()
        records = [json.loads(line) for line in rankings.splitlines()]
        all_completed = [record for record in records if record["status"] == "ok"]
        original_expected = [
            (dataset.name, graph["name"], entry.index, condition)
            for dataset in self.original_datasets
            for graph in original_graphs
            for entry in dataset.entries
            for condition in original_conditions
        ]
        original_keys = [ranking_key(record) for record in all_completed]
        if len(set(original_keys)) != len(original_keys) or not set(original_keys).issubset(original_expected):
            raise ValueError("Checkpoint includes duplicate or unexpected keys.")
        if len(all_completed) != self.manifest["completed_rankings"]:
            raise ValueError("Checkpoint ranking count does not match the manifest.")
        if not (
            self.manifest.get("continue_on_query_failure", False)
            or self.manifest.get("checkpoint_may_have_gaps", False)
        ) and original_keys != original_expected[:len(original_keys)]:
            raise ValueError("Saved rankings are not an intact prefix.")
        retained_graphs = {g["name"] for g in self.graphs}
        self.completed = [record for record in all_completed if record["graph"] in retained_graphs]
        if any(record["condition"] not in self.conditions for record in self.completed):
            raise ValueError("Only conditions without completed rankings may be removed.")
        expected = [
            (dataset.name, graph["name"], entry.index, condition)
            for dataset in self.datasets
            for graph in self.graphs
            for entry in dataset.entries
            for condition in self.conditions
        ]
        # A run that continues after query failures may contain gaps. Preserve
        # and verify all successful rows, retry only the missing keys.
        positions = {key: index for index, key in enumerate(expected)}
        keys = [ranking_key(record) for record in self.completed]
        if len(set(keys)) != len(keys) or any(key not in positions for key in keys):
            raise ValueError("Saved rankings contain duplicate or unexpected keys.")
        self.completed.sort(key=lambda record: positions[ranking_key(record)])
        self.may_have_gaps = (
            self.manifest.get("continue_on_query_failure", False)
            or self.manifest.get("checkpoint_may_have_gaps", False)
            or keys != expected[:len(keys)]
        )
        self.planned_rankings = len(expected)
        self.successful_queries = self._successful_queries()

    def _successful_queries(self) -> list[Path]:
        source = QueryStore(self.directory / "queries")
        successful = []
        for path in source.directory.glob("*.json"):
            if path.name == "cooldown.json":
                continue
            record = json.loads(path.read_text(encoding="utf-8"))
            if source.path(record["endpoint"], record["query"]) != path:
                raise ValueError(f"Query identity changed: {path.name}")
            if record["endpoint"] not in self.endpoints:
                continue
            if record["status"] in (429, 503):
                self._check_cooldown(record)
            try:
                source.read(record["endpoint"], record["query"])
            except QueryFailure:
                # Failed and incomplete responses remain untouched in the source run.
                continue
            successful.append(path)
        return successful

    def _check_cooldown(self, record):
        after = record.get("response_headers", {}).get("retry-after")
        checked = datetime.fromisoformat(record["retrieved_at"])
        if after and not after.isdigit():
            try:
                retry_at = parsedate_to_datetime(after)
            except ValueError:
                retry_at = checked + timedelta(seconds=60)
        else:
            retry_at = checked + timedelta(seconds=int(after) if after else 60)
        if datetime.now(timezone.utc) < retry_at:
            raise ValueError(f"Endpoint asked us to wait until {retry_at.isoformat()}.")

    def seed(self, store):
        recordings = store.directory / "queries"
        recordings.mkdir()
        for path in self.successful_queries:
            (recordings / path.name).write_bytes(path.read_bytes())
        cooldown = self.directory / "queries" / "cooldown.json"
        if cooldown.is_file():
            cooldowns = json.loads(cooldown.read_text())
            timings_path = self.directory / "queries" / "timings.jsonl"
            timings = [json.loads(line) for line in timings_path.read_text().splitlines()] if timings_path.is_file() else []
            for endpoint, state in cooldowns.items():
                if state.get("policy_version") != 2:
                    # Migrate the old conflated wait/spacing policy. Never alter
                    # the original server's required not_before timestamp.
                    rate_events = sum(t["endpoint"] == endpoint and t["status"] in (429, 503) for t in timings)
                    if rate_events == 1 and state["interval_seconds"] >= 60:
                        # Current incident has a single recorded throttle in this
                        # run. Preserve a conservative new minimum spacing.
                        state["legacy_interval_seconds"] = state["interval_seconds"]
                        state["interval_seconds"] = max(
                            2.0, self.manifest["request_settings"]["interval_seconds"] * 2,
                            store.manifest["request_settings"]["interval_seconds"],
                        )
                    state["policy_version"] = 2
            (recordings / "cooldown.json").write_text(json.dumps(cooldowns, indent=2))
        store.import_rankings(self.completed)
