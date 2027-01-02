import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from evaluation.evaluate import evaluate


class EvaluationTest(unittest.TestCase):
    def make_run(self, run, records):
        entries = [
            {"label": "person", "synset": "person.n.01", "ground_truth": {"yago": ["urn:truth"]}},
            {"label": "bird", "synset": "bird.n.01", "ground_truth": {"yago": []}},
        ]
        data = json.dumps({"entries": entries}).encode()
        (run / "datasets").mkdir()
        (run / "datasets/coco.json").write_bytes(data)
        (run / "manifest.json").write_text(json.dumps({
            "datasets": [{"name": "coco", "snapshot": "datasets/coco.json",
                          "sha256": hashlib.sha256(data).hexdigest(),
                          "selected_entries": 2, "total_entries": 2}],
            "graphs": [{"name": "yago", "endpoint": "http://127.0.0.1:7013/"}],
            "conditions": ["S|fq"], "planned_rankings": 2,
        }))
        with (run / "rankings.jsonl").open("w") as stream:
            for index, status, ranking in records:
                stream.write(json.dumps({"dataset": "coco", "graph": "yago",
                                         "condition": "S|fq", "entry_index": index,
                                         "label": entries[index]["label"], "synset": entries[index]["synset"],
                                         "status": status, "ranking": ranking}) + "\n")

    def test_prefixes_and_missing_ground_truth_remain_in_denominator(self):
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)
            self.make_run(run, [(0, "ok", [{"iri": "urn:wrong"}, {"iri": "urn:truth"}]),
                                (1, "ok", [])])
            row = evaluate(run)[0]
            self.assertEqual(row["n"], 2)
            self.assertEqual(row["missing_ground_truth"], 1)
            self.assertEqual([row["hit_at_1"], row["hit_at_3"], row["hit_at_5"]], [0, .5, .5])
            self.assertEqual(row["status"], "complete")

    def test_failed_or_pending_is_not_scored_as_miss(self):
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)
            self.make_run(run, [(0, "failed", None)])
            row = evaluate(run)[0]
            self.assertEqual((row["failed"], row["pending"], row["completed"]), (1, 1, 0))
            self.assertIsNone(row["hit_at_1"])
            self.assertEqual(row["status"], "incomplete")

    def test_duplicate_ranking_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            run = Path(root)
            self.make_run(run, [(0, "ok", []), (0, "ok", [])])
            with self.assertRaisesRegex(ValueError, "Duplicate ranking"):
                evaluate(run)
