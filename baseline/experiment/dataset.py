"""Frozen experiment inputs; only labels are provided to the linker."""

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Entry:
    index: int
    label: str
    synset: str


class Dataset:
    def __init__(self, path: Path, entry_limit: int | None = None):
        self.name = path.stem
        self.source_bytes = path.read_bytes()
        self.sha256 = hashlib.sha256(self.source_bytes).hexdigest()
        data = json.loads(self.source_bytes)
        self.source_commit = data["source_commit"]
        self.source_path = data["source_path"]
        self.total_entries = len(data["entries"])
        self.entries = [
            Entry(index, entry["label"], entry["synset"])
            for index, entry in enumerate(data["entries"][:entry_limit])
        ]

    def metadata(self) -> dict:
        return {
            "name": self.name,
            "source_commit": self.source_commit,
            "source_path": self.source_path,
            "sha256": self.sha256,
            "total_entries": self.total_entries,
            "selected_entries": len(self.entries),
            "snapshot": f"datasets/{self.name}.json",
        }
