"""Verify live progress and the read-only local dashboard API."""

import json
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from algorithm.knowledge_graph import Candidate, Wikidata
from algorithm.pel import PerceivedEntityLinker
from algorithm.query_client import QueryFailure
from experiment.conditions import SimpleQueryOnly
from experiment.dashboard import available_runs, make_handler, recent_rankings, run_snapshot, graph_setup_snapshot
from experiment.dataset import Dataset
from experiment.experiment import BASELINE
from experiment.run_store import RunStore


def fixture_run(root):
    dataset = Dataset(BASELINE / "data/ground_truth/coco.json", entry_limit=2)
    graph = Wikidata(None)
    condition = SimpleQueryOnly(PerceivedEntityLinker(graph))
    store = RunStore(root / "test-run", [dataset], {
        "mode": "live", "graphs": [{"name": graph.name}],
        "conditions": [condition.name], "planned_rankings": 2,
    })
    return dataset, graph, condition, store


class DashboardTest(unittest.TestCase):
    def test_progress_updates_before_and_after_conditions(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            dataset, graph, condition, store = fixture_run(root)
            store.start_condition(dataset, graph, dataset.entries[0], condition)
            snapshot = run_snapshot(root, "test-run")
            self.assertEqual(snapshot["current"]["label"], "person")
            self.assertEqual(snapshot["current"]["condition"], "S|fq")
            self.assertEqual(snapshot["completed_rankings"], 0)
            self.assertEqual(snapshot["recorded_queries"], 0)
            store.save_ranking(dataset, graph, dataset.entries[0], condition, [
                Candidate("urn:person", "person"),
            ])
            store.start_condition(dataset, graph, dataset.entries[1], condition)
            snapshot = run_snapshot(root, "test-run")
            self.assertEqual(snapshot["current"]["label"], "bicycle")
            self.assertEqual(snapshot["completed_rankings"], 1)
            self.assertEqual(snapshot["groups"][0]["completed"], 1)
            self.assertEqual(snapshot["recent"][0]["ranking"][0]["iri"], "urn:person")
            store.save_failure(dataset, graph, dataset.entries[1], condition, QueryFailure("fixture"))
            store.finish("incomplete")
            snapshot = run_snapshot(root, "test-run")
            self.assertEqual(snapshot["status"], "incomplete")
            self.assertIsNone(snapshot["current"])
            self.assertEqual(snapshot["failed_rankings"], 1)
            self.assertEqual(snapshot["groups"][0]["failed"], 1)
            self.assertEqual(snapshot["recent"][0]["status"], "failed")
            self.assertIsNone(snapshot["recent"][0]["ranking"])

    def test_tail_ignores_partially_written_record(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "rankings.jsonl"
            path.write_bytes(b'{"label":"person"}\n{"label":"bicycle"}\n{"label":"')
            self.assertEqual(
                [row["label"] for row in recent_rankings(path)], ["bicycle", "person"]
            )

    def test_setup_snapshot_command_progress(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "yago").mkdir()
            (root / "yago" / "file.zip.part").write_bytes(b"abc")
            (root / "yago-download-manifest.json").write_text(json.dumps([{"path": "yago/file.zip", "bytes": 10}]))
            (root / "yago-download-manifest-status.json").write_text(json.dumps({"state": "running", "files": [{"state": "downloading"}]}))
            index = root / "indexes/yago-4.6"
            index.mkdir(parents=True)
            (index / "pipeline-status.json").write_text(json.dumps({"state": "indexing"}))
            (index / "index.log").write_text("INFO: Triples parsed: 123,456 [average speed 0.7 M/s]\n")
            result = graph_setup_snapshot(root)[0]
            self.assertEqual(result["downloaded_bytes"], 3)
            self.assertEqual(result["total_bytes"], 10)
            self.assertEqual(result["parsed_triples"], 123456)
            self.assertEqual(result["stage"], "indexing")

    def test_api_serves_local_runs_and_rejects_other_paths(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            dataset, graph, condition, store = fixture_run(root)
            store.start_condition(dataset, graph, dataset.entries[0], condition)
            self.assertEqual(available_runs(root)[0]["name"], "test-run")
            with ThreadingHTTPServer(("127.0.0.1", 0), make_handler(root)) as server:
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                base = f"http://127.0.0.1:{server.server_port}"
                try:
                    with urlopen(base + "/") as page:
                        self.assertIn(b"Experiment monitor", page.read())
                    for asset in ("/styles.css", "/app.js"):
                        with urlopen(base + asset) as response:
                            self.assertEqual(response.status, 200)
                    with urlopen(base + "/api/runs") as response:
                        self.assertEqual(json.load(response)[0]["name"], "test-run")
                    with urlopen(base + "/api/run?name=test-run") as response:
                        self.assertEqual(json.load(response)["current"]["label"], "person")
                    for path in ("/api/run?name=..", "/api/run?name=../test-run", "/manifest.json"):
                        with self.assertRaises(HTTPError) as error:
                            urlopen(base + path)
                        self.assertEqual(error.exception.code, 404)
                    with self.assertRaises(HTTPError) as error:
                        urlopen(Request(base + "/api/runs", headers={"Host": "example.org"}))
                    self.assertEqual(error.exception.code, 403)
                finally:
                    server.shutdown()
                    thread.join()


if __name__ == "__main__":
    unittest.main()
