"""Exact recovered query definitions and historical graph mode."""

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from algorithm.queries import SimpleQuery
from algorithm.query_client import QueryStore
from experiment.experiment import main
from experiment.graph_configuration import HistoricalDBpedia, HistoricalWikidata
from experiment.historical_queries import (
    HISTORICAL_QUERIES, historical_generic_classes, historical_wikidata_classes,
)


class HistoricalQueriesTest(unittest.TestCase):
    def test_exact_author_query_hashes(self):
        expected = {
            "S": "0153552d04ed7b10c27dc3065cd8efe6b04139e1be2fcfd750fa16c6475ec007",
            "S_links": "353d33bd083d3ea87e8f6f3d9f0cfc754b87bbd0a4cce5588f9e72bdb32390e5",
            "L": "cf790be2fb404b7421076827d502f5eb59a8e82c1f9ccd69b0a3226151bae1e1",
            "L_links": "6677106653d51da162d70d7adf7a7bf795a415a32f0b0b03462b0850db09af73",
        }
        for name, query in HISTORICAL_QUERIES.items():
            self.assertEqual(hashlib.sha256(query.build("person", 5).encode()).hexdigest(), expected[name])
        self.assertEqual(hashlib.sha256(historical_generic_classes("urn:entity", 1).encode()).hexdigest(),
                         "18682a7ffdeb327664d437ee2a0e2eb999ea0f8c99c23aa02041424fb2a7e38a")
        self.assertEqual(hashlib.sha256(historical_wikidata_classes("urn:entity", 1).encode()).hexdigest(),
                         "99f8208becdcaa9be4a392d40ac01f533ff972c89c469c61936ebd4cc58d879b")

    def test_historical_graph_executes_individual_original_queries_and_caches(self):
        class FixtureClient:
            def __init__(self):
                self.queries = []

            def execute(self, endpoint, query):
                self.queries.append(query)
                if "?classLabel" in query:
                    return {"results": {"bindings": [{
                        "entity": {"type": "uri", "value": "urn:entity"},
                    }]}}
                return {"results": {"bindings": [{
                    "entity": {"type": "uri", "value": "urn:entity"},
                }]}}

        client = FixtureClient()
        graph = HistoricalDBpedia(client)
        candidates = graph.retrieve_many(SimpleQuery(), ["person", "somebody"], 5)
        self.assertEqual([candidate.source_name for candidate in candidates], ["person", "somebody"])
        self.assertEqual(client.queries, [HISTORICAL_QUERIES["S"].build(name, 5) for name in ("person", "somebody")])
        self.assertEqual(graph.retrieve(SimpleQuery(), "person", 5), candidates[:1])
        self.assertEqual(graph.class_labels_many(["urn:entity"], 1), {"urn:entity": []})
        self.assertEqual(client.queries[-1], historical_generic_classes("urn:entity", 1))
        self.assertEqual(graph.class_labels_many(["urn:entity"], 1), {"urn:entity": []})
        self.assertEqual(len(client.queries), 3)

    def test_historical_cli_replay_uses_original_queries(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            recordings = root / "recordings"
            query_store = QueryStore(recordings)
            for query in HISTORICAL_QUERIES.values():
                binding = {"entity": {"type": "uri", "value": "urn:original"}}
                if query.count_links:
                    binding["linkout"] = {"type": "literal", "value": "10"}
                query_store.write(
                    HistoricalWikidata(None).endpoint, query.build("person", 5), 200,
                    json.dumps({"results": {"bindings": [binding]}}).encode(),
                )
            output = root / "run"
            with patch("algorithm.query_client.urlopen", side_effect=AssertionError("network")):
                self.assertEqual(main([
                    "--mode", "replay", "--query-style", "historical",
                    "--recordings", str(recordings), "--dataset", "coco",
                    "--graph", "wikidata", "--entry-limit", "1", "--run-dir", str(output),
                    "--condition", "S|fq", "S_links|fq", "L|fq", "L_links|fq",
                ]), 0)
            manifest = json.loads((output / "manifest.json").read_text())
            self.assertEqual(manifest["query_style"], "historical")
            self.assertEqual(manifest["completed_rankings"], 4)
