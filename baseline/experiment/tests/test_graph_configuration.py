"""Transport-level splitting retains all entities and existing per-entity limits."""

import unittest
from unittest.mock import patch

from algorithm.knowledge_graph import DBpedia
from algorithm.queries import LabelQuery, SimpleQuery
from experiment.graph_configuration import (
    DBpediaWithSmallParentBatches, FlatLabelQuery, BatchedHistoricalWikidata, DeterministicHistoricalWikidata,
    DeterministicHistoricalYAGO, DeterministicHistoricalDBpedia, graph_metadata,
)


class GraphConfigurationTest(unittest.TestCase):
    def test_dbpedia_splits_parent_requests_without_dropping_entities(self):
        graph = DBpediaWithSmallParentBatches(None)
        iris = [f"urn:entity-{i}" for i in range(13)]
        with patch.object(DBpedia, "class_labels_many", autospec=True) as request:
            request.side_effect = lambda graph, batch, limit: {iri: ["class"] for iri in batch}
            labels = graph.class_labels_many(iris, 1)
            self.assertEqual([len(call.args[1]) for call in request.call_args_list], [5, 5, 3])
            self.assertTrue(all(call.args[2] == 1 for call in request.call_args_list))
            self.assertEqual(labels, {iri: ["class"] for iri in iris})

    def test_dbpedia_label_candidate_requests_are_individual(self):
        graph = DBpediaWithSmallParentBatches(None)
        with patch.object(DBpedia, "retrieve_many", autospec=True) as request:
            request.side_effect = lambda graph, query, names, limit: names
            labels = ["person", "mortal", "individual"]
            self.assertEqual(graph.retrieve_many(LabelQuery(), labels, 5), labels)
            self.assertTrue(all(isinstance(call.args[1], FlatLabelQuery) for call in request.call_args_list))
            self.assertEqual([call.args[2] for call in request.call_args_list], [
                ["person"], ["mortal"], ["individual"],
            ])
            request.reset_mock()
            self.assertEqual(graph.retrieve_many(SimpleQuery(), labels, 5), labels)
            self.assertEqual(request.call_count, 1)

    def test_historical_v2_batch_preserves_independent_limits_and_empty_classes(self):
        class Fixture:
            def __init__(self):
                self.queries = []
            def execute(self, endpoint, query):
                self.queries.append(query)
                if "?classLabel" in query:
                    return {"results": {"bindings": [
                        {"sourceIndex": {"value": "0"}, "entity": {"value": "urn:a"}, "classLabel": {"value": "person"}},
                        {"sourceIndex": {"value": "1"}, "entity": {"value": "urn:b"}},
                    ]}}
                return {"results": {"bindings": [
                    {"sourceIndex": {"value": "0"}, "entity": {"type": "uri", "value": "urn:a"}},
                    {"sourceIndex": {"value": "1"}, "entity": {"type": "uri", "value": "urn:b"}},
                ]}}
        client = Fixture()
        graph = BatchedHistoricalWikidata(client, endpoint="https://query-next.wikidata.org/sparql")
        candidates = graph.retrieve_many(SimpleQuery(), ["person", "human"], 5)
        self.assertEqual([x.iri for x in candidates], ["urn:a", "urn:b"])
        self.assertEqual([x.source_name for x in candidates], ["person", "human"])
        self.assertEqual(client.queries[0].count("LIMIT 5"), 2)
        self.assertEqual(client.queries[0].count("UNION"), 3)
        labels = graph.class_labels_many(["urn:a", "urn:b"], 1)
        self.assertEqual(labels, {"urn:a": ["person"], "urn:b": []})
        self.assertEqual(client.queries[1].count("LIMIT 1"), 2)
        self.assertEqual(graph.class_labels_many(["urn:a", "urn:b"], 1), labels)
        self.assertEqual(len(client.queries), 2)
        self.assertEqual(graph_metadata(graph)["label_candidate_syntax"], "historical_grouped_subqueries")

    def test_deterministic_parent_priority_and_empty_in_all_graphs(self):
        for graph_class in (DeterministicHistoricalWikidata, DeterministicHistoricalYAGO,
                            DeterministicHistoricalDBpedia):
            with self.subTest(graph=graph_class.name):
                class Fixture:
                    def __init__(self):
                        self.queries = []
                    def execute(self, endpoint, query):
                        self.queries.append(query)
                        return {"results": {"bindings": [
                            {"entity": {"value": "urn:a"}, "relation": {"value": subclass},
                             "chosenLabel": {"value": "aardvark"}},
                            {"entity": {"value": "urn:a"}, "relation": {"value": instance},
                             "chosenLabel": {"value": "zebra"}},
                            {"entity": {"value": "urn:b"}, "relation": {"value": subclass},
                             "chosenLabel": {"value": "bird"}},
                        ]}}
                client = Fixture()
                graph = graph_class(client)
                instance, subclass = graph.parent_relations
                labels = graph.class_labels_many(["urn:a", "urn:b", "urn:c"], 1)
                self.assertEqual(labels, {"urn:a": ["zebra"], "urn:b": ["bird"], "urn:c": []})
                self.assertIn("MIN(STR(?classLabel))", client.queries[0])
                self.assertIn(f"<{instance}> <{subclass}>", client.queries[0])
                self.assertIn("GROUP BY ?entity ?relation", client.queries[0])
                self.assertEqual(graph.class_labels_many(["urn:a", "urn:b", "urn:c"], 1), labels)
                self.assertEqual(len(client.queries), 1)
                self.assertEqual(graph_metadata(graph)["parent_selection"], "instance_first_min_english_label")
                with self.assertRaises(ValueError):
                    graph.class_labels_many(["urn:a"], 2)
