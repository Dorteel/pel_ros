"""A stopped live run resumes without repeating successful requests."""

import json
import tempfile
import unittest
from pathlib import Path
from urllib.error import URLError
from unittest.mock import MagicMock, patch

from experiment.experiment import main


def response():
    mock = MagicMock()
    mock.__enter__.return_value = mock
    mock.status = 200
    mock.headers = {}
    mock.read.return_value = b'{"results":{"bindings":[]}}'
    return mock


class CheckpointTest(unittest.TestCase):
    def test_resume_reuses_success_and_retries_only_failure(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            original = parent / "original"
            args = [
                "--mode", "live", "--user-agent", "fixture", "--max-attempts", "1",
                "--dataset", "coco", "--graph", "wikidata", "--condition", "S|fq",
                "--entry-limit", "2", "--run-dir", str(original),
            ]
            with patch("algorithm.query_client.time.sleep"), patch(
                "algorithm.query_client.urlopen", side_effect=[response(), URLError("failed")]
            ):
                self.assertEqual(main(args), 2)
            original_bytes = (original / "rankings.jsonl").read_bytes()
            continuation = parent / "continuation"
            with patch("algorithm.query_client.urlopen", return_value=response()) as urlopen:
                self.assertEqual(main([
                    "--resume", str(original), "--run-dir", str(continuation)
                ]), 0)
                self.assertEqual(urlopen.call_count, 1)
            self.assertEqual((original / "rankings.jsonl").read_bytes(), original_bytes)
            self.assertEqual(len(list((original / "queries").glob("*.json"))), 2)
            manifest = json.loads((continuation / "manifest.json").read_text())
            self.assertEqual(manifest["status"], "complete")
            self.assertEqual(manifest["completed_rankings"], 2)
            self.assertEqual(manifest["reused_rankings"], 1)
            self.assertEqual(manifest["reused_queries"], 1)
            rows = [json.loads(line) for line in (continuation / "rankings.jsonl").read_text().splitlines()]
            self.assertEqual([row["label"] for row in rows], ["person", "bicycle"])
            self.assertTrue(all(row["status"] == "ok" for row in rows))

    def test_resume_can_drop_unfinished_condition(self):
        with tempfile.TemporaryDirectory() as temporary:
            original = Path(temporary) / "original"
            continuation = Path(temporary) / "continuation"
            with patch("algorithm.query_client.time.sleep"), patch(
                "algorithm.query_client.urlopen", side_effect=[response(), URLError("failed")]
            ):
                self.assertEqual(main([
                    "--mode", "live", "--user-agent", "fixture", "--max-attempts", "1", "--dataset", "coco",
                    "--graph", "wikidata", "--condition", "S|fq", "L|fq",
                    "--entry-limit", "1", "--run-dir", str(original),
                ]), 2)
            with patch("algorithm.query_client.urlopen", side_effect=AssertionError("network")):
                self.assertEqual(main([
                    "--resume", str(original), "--condition", "S|fq",
                    "--run-dir", str(continuation),
                ]), 0)
            manifest = json.loads((continuation / "manifest.json").read_text())
            self.assertEqual(manifest["conditions"], ["S|fq"])
            self.assertEqual(manifest["planned_rankings"], 1)
            self.assertEqual(manifest["reused_rankings"], 1)

    def test_continue_after_failure_and_resume_only_missing_rankings(self):
        with tempfile.TemporaryDirectory() as temporary:
            original = Path(temporary) / "original"
            continuation = Path(temporary) / "continuation"
            with patch("algorithm.query_client.time.sleep"), patch(
                "algorithm.query_client.urlopen",
                side_effect=[URLError("failed"), response(), response()]
            ) as urlopen:
                self.assertEqual(main([
                    "--mode", "live", "--user-agent", "fixture", "--max-attempts", "1",
                    "--dataset", "coco", "--graph", "wikidata", "--condition", "S|fq",
                    "--entry-limit", "3", "--run-dir", str(original),
                    "--continue-on-query-failure",
                ]), 2)
                self.assertEqual(urlopen.call_count, 3)
            rows = [json.loads(line) for line in (original / "rankings.jsonl").read_text().splitlines()]
            self.assertEqual([row["status"] for row in rows], ["failed", "ok", "ok"])
            self.assertEqual(rows[0]["error_kind"], "query_failure")
            self.assertEqual(rows[0]["query_error"]["type"], "network_failure")
            self.assertIsNotNone(rows[0]["query_record"])
            self.assertIsNone(rows[0]["ranking"])
            self.assertEqual(rows[1]["ranking"], [])
            manifest = json.loads((original / "manifest.json").read_text())
            self.assertEqual(manifest["completed_rankings"], 2)
            self.assertEqual(manifest["failed_rankings"], 1)
            self.assertEqual(manifest["status"], "incomplete")
            with patch("algorithm.query_client.urlopen", return_value=response()) as urlopen:
                self.assertEqual(main([
                    "--resume", str(original), "--run-dir", str(continuation)
                ]), 0)
                self.assertEqual(urlopen.call_count, 1)
            results = [json.loads(line) for line in (continuation / "rankings.jsonl").read_text().splitlines()]
            self.assertEqual(len(results), 3)
            self.assertEqual({row["entry_index"] for row in results}, {0, 1, 2})
            self.assertTrue(all(row["status"] == "ok" for row in results))

    def test_extend_pilot_to_larger_frozen_dataset_and_select_graph(self):
        with tempfile.TemporaryDirectory() as temporary:
            original = Path(temporary) / "original"
            continuation = Path(temporary) / "continuation"
            with patch("algorithm.query_client.time.sleep"), patch(
                "algorithm.query_client.urlopen",
                side_effect=[response(), URLError("failed")]
            ):
                self.assertEqual(main([
                    "--mode", "live", "--user-agent", "fixture", "--max-attempts", "1",
                    "--dataset", "coco", "--graph", "wikidata", "dbpedia",
                    "--condition", "S|fq", "--entry-limit", "1", "--run-dir", str(original),
                ]), 2)
            with patch("algorithm.query_client.time.sleep"), patch(
                "algorithm.query_client.urlopen", return_value=response()
            ) as urlopen:
                self.assertEqual(main([
                    "--resume", str(original), "--graph", "wikidata",
                    "--entry-limit", "3", "--run-dir", str(continuation),
                ]), 0)
                self.assertEqual(urlopen.call_count, 2)
            manifest = json.loads((continuation / "manifest.json").read_text())
            self.assertEqual(manifest["planned_rankings"], 3)
            self.assertEqual(manifest["reused_rankings"], 1)
            self.assertEqual(manifest["reused_queries"], 1)
            self.assertEqual(manifest["datasets"][0]["selected_entries"], 3)
            self.assertEqual([graph["name"] for graph in manifest["graphs"]], ["wikidata"])
