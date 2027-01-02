"""Offline runner tests: real ground truth, immutable recorded responses."""

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from algorithm.knowledge_graph import DBpedia, Wikidata, YAGO
from algorithm.queries import (
    LabelQuery,
    LabelQueryOrderedByLinkCount,
    SimpleQuery,
    SimpleQueryOrderedByLinkCount,
)
from algorithm.query_client import QueryStore
from experiment.conditions import CONDITIONS
from experiment.experiment import BASELINE, main


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def ranking_records(directory):
    return [
        json.loads(line)
        for line in (directory / "rankings.jsonl").read_text().splitlines()
    ]


class ExperimentTest(unittest.TestCase):
    def run_replay(self, directory, recordings, *extra):
        return main([
            "--mode", "replay", "--recordings", str(recordings),
            "--dataset", "coco", "--graph", "wikidata", "--condition", "S|fq",
            "--entry-limit", "1", "--run-dir", str(directory), *extra,
        ])

    def test_completed_replay_saves_rankings_and_frozen_source(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            query = SimpleQuery().build("person", 5)
            store = QueryStore(recordings)
            store.write(Wikidata(None).endpoint, query, 200, json.dumps({
                "results": {"bindings": [{
                    "entity": {"type": "uri", "value": "urn:person"},
                }]}
            }).encode())
            directory = parent / "run"
            with patch(
                "algorithm.query_client.urlopen", side_effect=AssertionError("network")
            ):
                self.assertEqual(self.run_replay(directory, recordings), 0)

            records = ranking_records(directory)
            self.assertEqual(len(records), 1)
            self.assertEqual(records[0]["label"], "person")
            self.assertEqual(records[0]["entry_index"], 0)
            self.assertEqual(records[0]["condition"], "S|fq")
            self.assertEqual(records[0]["status"], "ok")
            self.assertEqual(records[0]["ranking"][0]["iri"], "urn:person")
            self.assertNotIn("ground_truth", records[0])
            manifest = read_json(directory / "manifest.json")
            self.assertEqual(manifest["status"], "complete")
            self.assertEqual(manifest["planned_rankings"], 1)
            self.assertEqual(manifest["completed_rankings"], 1)
            original = (BASELINE / "data/ground_truth/coco.json").read_bytes()
            self.assertEqual((directory / "datasets/coco.json").read_bytes(), original)
            self.assertEqual(
                manifest["datasets"][0]["sha256"],
                hashlib.sha256(original).hexdigest(),
            )
            self.assertEqual(manifest["datasets"][0]["total_entries"], 80)
            self.assertEqual(manifest["datasets"][0]["selected_entries"], 1)

    def test_wikidata_v2_endpoint_is_recorded_and_replayed_separately(self):
        from experiment.historical_queries import HISTORICAL_QUERIES
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            endpoint = "https://query-next.wikidata.org/sparql"
            QueryStore(recordings).write(
                endpoint, HISTORICAL_QUERIES["S"].build("person", 5),
                200, b'{"results":{"bindings":[{"entity":{"type":"uri","value":"urn:person"}}]}}',
            )
            directory = parent / "v2"
            with patch("algorithm.query_client.urlopen", side_effect=AssertionError("network")):
                self.assertEqual(self.run_replay(
                    directory, recordings, "--query-style", "historical",
                    "--wikidata-endpoint", endpoint,
                ), 0)
            manifest = read_json(directory / "manifest.json")
            self.assertEqual(manifest["graphs"][0]["endpoint"], endpoint)
            self.assertEqual(manifest["graphs"][0]["label_candidate_syntax"], "historical_exact")
            self.assertEqual(ranking_records(directory)[0]["ranking"][0]["iri"], "urn:person")

    def test_missing_replay_is_failed_not_empty(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            recordings.mkdir()
            directory = parent / "run"
            with patch(
                "algorithm.query_client.urlopen", side_effect=AssertionError("network")
            ):
                self.assertEqual(self.run_replay(directory, recordings), 2)
            record = ranking_records(directory)[0]
            self.assertEqual(record["status"], "failed")
            self.assertIsNone(record["ranking"])
            manifest = read_json(directory / "manifest.json")
            self.assertEqual(manifest["status"], "incomplete")
            self.assertEqual(manifest["completed_rankings"], 0)
            self.assertEqual(manifest["failed_rankings"], 1)

    def test_empty_success_is_a_real_empty_ranking(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            QueryStore(recordings).write(
                Wikidata(None).endpoint, SimpleQuery().build("person", 5),
                200, b'{"results":{"bindings":[]}}',
            )
            directory = parent / "run"
            self.assertEqual(self.run_replay(directory, recordings), 0)
            record = ranking_records(directory)[0]
            self.assertEqual(record["status"], "ok")
            self.assertEqual(record["ranking"], [])

    def test_full_condition_matrix_on_two_frozen_entries(self):
        class FixtureWordNet:
            def names(self, label):
                return [label]

            def distance(self, first, second):
                return 0

            def synsets(self, label):
                return []

        class QueryCapture:
            def execute(self, endpoint, query):
                self.query = query
                return {"results": {"bindings": []}}

        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            store = QueryStore(recordings)
            query_classes = (
                SimpleQuery, SimpleQueryOrderedByLinkCount,
                LabelQuery, LabelQueryOrderedByLinkCount,
            )
            graph_classes = (Wikidata, DBpedia, YAGO)
            for dataset, label in (("coco", "person"), ("visual_genome", "bird")):
                for graph_class in graph_classes:
                    capture = QueryCapture()
                    graph = graph_class(capture)
                    candidate_iri = "urn:" + label
                    for query_class in query_classes:
                        query = query_class()
                        binding = {"entity": {"type": "uri", "value": candidate_iri}}
                        if query.count_links:
                            binding["linkout"] = {"type": "literal", "value": "5"}
                        body = json.dumps({"results": {"bindings": [binding]}})
                        store.write(
                            graph.endpoint, query.build(label, 5), 200, body.encode()
                        )
                    graph.class_labels(candidate_iri, 1)
                    store.write(
                        graph.endpoint, capture.query, 200,
                        b'{"results":{"bindings":[]}}',
                    )

            directory = parent / "run"
            with patch("algorithm.pel.WordNet", return_value=FixtureWordNet()), patch(
                "algorithm.query_client.urlopen", side_effect=AssertionError("network")
            ):
                self.assertEqual(main([
                    "--mode", "replay", "--recordings", str(recordings),
                    "--entry-limit", "1", "--run-dir", str(directory),
                ]), 0)

            records = ranking_records(directory)
            expected_order = [
                (dataset, graph_class.name, label, condition.name)
                for dataset, label in (("coco", "person"), ("visual_genome", "bird"))
                for graph_class in graph_classes
                for condition in CONDITIONS
            ]
            self.assertEqual([
                (row["dataset"], row["graph"], row["label"], row["condition"])
                for row in records
            ], expected_order)
            self.assertEqual(len(records), 72)
            self.assertTrue(all(row["status"] == "ok" for row in records))
            manifest = read_json(directory / "manifest.json")
            self.assertEqual(manifest["completed_rankings"], 72)

    def test_partial_run_preserves_completed_ranking(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            QueryStore(recordings).write(
                Wikidata(None).endpoint, SimpleQuery().build("person", 5),
                200, b'{"results":{"bindings":[]}}',
            )
            directory = parent / "run"
            self.assertEqual(
                self.run_replay(directory, recordings, "--entry-limit", "2"), 2
            )
            records = ranking_records(directory)
            self.assertEqual([row["status"] for row in records], ["ok", "failed"])
            self.assertEqual([row["label"] for row in records], ["person", "bicycle"])
            manifest = read_json(directory / "manifest.json")
            self.assertEqual(manifest["planned_rankings"], 2)
            self.assertEqual(manifest["completed_rankings"], 1)
            self.assertEqual(manifest["failed_rankings"], 1)

    def test_live_mode_records_response_for_replay(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.read.return_value = b'{"results":{"bindings":[]}}'
            directory = parent / "live"
            with patch(
                "algorithm.query_client.urlopen", return_value=response
            ) as urlopen:
                self.assertEqual(main([
                    "--mode", "live", "--user-agent", "offline-fixture",
                    "--dataset", "coco", "--graph", "wikidata",
                    "--condition", "S|fq", "--entry-limit", "1",
                    "--run-dir", str(directory),
                ]), 0)
                self.assertEqual(urlopen.call_count, 1)
            recordings = directory / "queries"
            self.assertEqual(len(list(recordings.glob("*.json"))), 1)
            replay_directory = parent / "replay"
            with patch(
                "algorithm.query_client.urlopen", side_effect=AssertionError("network")
            ):
                self.assertEqual(self.run_replay(replay_directory, recordings), 0)
            self.assertEqual(
                ranking_records(directory), ranking_records(replay_directory)
            )

    def test_existing_runs_are_never_overwritten(self):
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            directory = parent / "existing"
            directory.mkdir()
            before = directory / "manifest.json"
            before.write_text("original")
            with self.assertRaises(SystemExit) as error:
                self.run_replay(directory, parent)
            self.assertEqual(error.exception.code, 2)
            self.assertEqual(before.read_text(), "original")


    def test_local_snapshot_records_provenance_and_explicit_prefixes(self):
        from experiment.graph_configuration import LocalHistoricalYAGO
        from experiment.historical_queries import HISTORICAL_QUERIES
        with tempfile.TemporaryDirectory() as temporary:
            parent = Path(temporary)
            recordings = parent / "recordings"
            endpoint = "http://127.0.0.1:7013/"
            local = parent / "snapshot.json"
            snapshot = {
                "graph": "yago", "endpoint": endpoint,
                "verified_inputs": [{"sha256": "fixture"}], "index_image": "fixture",
            }
            local.write_text(json.dumps(snapshot))
            query = LocalHistoricalYAGO.class_prefixes + HISTORICAL_QUERIES["L"].build("person", 5)
            QueryStore(recordings).write(
                endpoint, query, 200, b'{"results":{"bindings":[]}}',
            )
            directory = parent / "run"
            with patch("algorithm.query_client.urlopen", side_effect=AssertionError("network")):
                self.assertEqual(main([
                    "--mode", "replay", "--recordings", str(recordings),
                    "--local-snapshot", str(local), "--dataset", "coco",
                    "--condition", "L|fq", "--entry-limit", "1",
                    "--run-dir", str(directory),
                ]), 0)
            manifest = read_json(directory / "manifest.json")
            self.assertEqual(manifest["acquisition"], "local_snapshot")
            self.assertEqual(manifest["local_snapshot"], snapshot)
            self.assertEqual(manifest["graphs"][0]["endpoint"], endpoint)


if __name__ == "__main__":
    unittest.main()

