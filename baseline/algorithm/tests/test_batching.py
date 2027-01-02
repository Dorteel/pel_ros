"""Verify true SPARQL batching on an isolated RDF graph."""

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from algorithm.knowledge_graph import DBpedia
from algorithm.queries import (
    SimpleQuery, SimpleQueryOrderedByLinkCount, LabelQuery, LabelQueryOrderedByLinkCount,
)
from algorithm.query_client import LiveRecordingClient, QueryFailure, QueryStore


@unittest.skipUnless(importlib.util.find_spec("rdflib"), "RDFLib not installed")
class BatchQueryTest(unittest.TestCase):
    def setUp(self):
        from rdflib import Graph, Literal, RDF, RDFS, URIRef

        self.rdf = Graph()
        for name in ("couch", "sofa", "settee"):
            for index in range(3):
                entity = URIRef(f"urn:{name}:{index}")
                self.rdf.add((entity, RDFS.label, Literal(name, lang="en")))
                for class_name in ("furniture", "object"):
                    class_iri = URIRef(f"urn:{class_name}")
                    self.rdf.add((entity, RDF.type, class_iri))
                    self.rdf.add((class_iri, RDFS.label, Literal(class_name, lang="en")))
        self.calls = []

    def execute(self, endpoint, query):
        self.calls.append(query)
        return json.loads(self.rdf.query(query).serialize(format="json"))

    def test_batch_keeps_limit_for_every_name(self):
        for query_class in (
            SimpleQuery, SimpleQueryOrderedByLinkCount,
            LabelQuery, LabelQueryOrderedByLinkCount,
        ):
            graph = DBpedia(self)
            before = len(self.calls)
            result = graph.retrieve_many(query_class(), ["couch", "sofa", "settee"], 2)
            self.assertEqual(len(self.calls) - before, 1)
            self.assertEqual([candidate.source_name for candidate in result], [
                "couch", "couch", "sofa", "sofa", "settee", "settee",
            ])
            self.assertEqual(len({candidate.iri for candidate in result}), 6)
            if query_class.count_links:
                self.assertTrue(all(candidate.link_count == 3 for candidate in result))

    def test_cache_shares_original_candidates_and_parent_batches(self):
        graph = DBpedia(self)
        query = SimpleQuery()
        original = graph.retrieve(query, "couch", 2)
        candidates = graph.retrieve_many(query, ["couch", "sofa", "settee"], 2)
        self.assertEqual(candidates[:2], original)
        self.assertEqual(len(self.calls), 2)
        self.assertIn("UNION", self.calls[-1])
        self.assertEqual(graph.retrieve_many(query, ["couch", "sofa", "settee"], 2), candidates)
        self.assertEqual(len(self.calls), 2)
        iris = [candidate.iri for candidate in candidates]
        classes = graph.class_labels_many(iris, 1)
        self.assertEqual(len(self.calls), 3)
        self.assertEqual(classes, {iri: ["furniture"] for iri in iris})
        self.assertEqual(graph.class_labels_many(iris[::-1], 1), classes)
        self.assertEqual(len(self.calls), 3)


class BatchTransportTest(unittest.TestCase):
    def test_long_query_uses_post(self):
        with tempfile.TemporaryDirectory() as temporary:
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.headers = {"Content-Type": "application/sparql-results+json"}
            response.read.return_value = b'{"results":{"bindings":[]}}'
            client = LiveRecordingClient(temporary, "fixture", interval_seconds=0)
            query = SimpleQuery().build_batch(["x" * 50 for _ in range(5)], 5)
            with patch("algorithm.query_client.urlopen", return_value=response) as urlopen:
                client.execute("https://example.invalid/sparql", query)
                request = urlopen.call_args.args[0]
                self.assertEqual(request.get_method(), "POST")
                self.assertIn(b"query=", request.data)

    def test_partial_dbpedia_response_not_accepted(self):
        with tempfile.TemporaryDirectory() as temporary:
            store = QueryStore(Path(temporary))
            store.write(
                "https://dbpedia.org/sparql", "query", 200,
                b'{"results":{"bindings":[]}}', headers={"X-SQL-State": "S1TAT"},
            )
            with self.assertRaisesRegex(QueryFailure, "partial"):
                store.read("https://dbpedia.org/sparql", "query")
