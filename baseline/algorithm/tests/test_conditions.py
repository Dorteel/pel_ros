import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from experiment.conditions import (
    CONDITIONS,
    CandidateSelection,
    CandidateSelectionAndDisambiguation,
    SimpleQueryOnly,
    SimpleQueryOrderedByLinkCountWithCandidateSelection,
    SimpleQueryWithCandidateSelection,
    SimpleQueryWithCandidateSelectionAndDisambiguation,
)
from algorithm.knowledge_graph import Candidate, Wikidata, DBpedia, YAGO
from algorithm.pel import PerceivedEntityLinker
from algorithm.queries import (
    SimpleQuery,
    SimpleQueryOrderedByLinkCount,
    LabelQuery,
    LabelQueryOrderedByLinkCount,
)
from algorithm.query_client import LiveRecordingClient, ReplayClient, QueryFailure


class Synset:
    def __init__(self, name):
        self.name = name

    def path_similarity(self, other):
        return 1.0 if self.name == other.name else 0.1


class FixtureWordNet:
    def names(self, label):
        return ["sofa", label]

    def distance(self, label, name):
        return 0 if label == name else 1

    def synsets(self, name):
        return [Synset(name)]


class FixtureGraph:
    def __init__(self):
        self.retrieval_calls = []
        self.class_calls = []

    def retrieve(self, query, name, limit):
        self.retrieval_calls.append((query.name, name, limit))
        if name == "couch":
            return [
                Candidate("urn:wrong", name, 12),
                Candidate("urn:right", name, 2),
            ]
        return [
            Candidate("urn:right", name, 2),
            Candidate("urn:other", name, 9),
        ]

    def retrieve_many(self, query, names, limit):
        return [candidate for name in names for candidate in self.retrieve(query, name, limit)]

    def class_labels_many(self, iris, limit):
        return {iri: self.class_labels(iri, limit) for iri in iris}

    def class_labels(self, iri, limit):
        self.class_calls.append((iri, limit))
        return ["couch"] if iri == "urn:right" else ["city"]


def iris(candidates):
    return [candidate.iri for candidate in candidates]


class ConditionsTest(unittest.TestCase):
    def test_twelve_conditions(self):
        expected = {
            f"{query}|{process}"
            for query in ("S", "S_links", "L", "L_links")
            for process in ("fq", "fc", "fc+fd")
        }
        self.assertEqual(len(CONDITIONS), 12)
        self.assertEqual({cls.name for cls in CONDITIONS}, expected)
        for cls in CONDITIONS:
            graph = FixtureGraph()
            linker = PerceivedEntityLinker(graph, FixtureWordNet())
            instance = cls(linker)
            result = instance.run("couch")
            self.assertTrue(result)
            self.assertEqual(
                len(graph.retrieval_calls),
                2 if isinstance(instance, CandidateSelection) else 1,
            )
            self.assertEqual(
                len(graph.class_calls),
                3 if isinstance(instance, CandidateSelectionAndDisambiguation) else 0,
            )
            self.assertEqual(len(iris(result)), len(set(iris(result))))

    def test_query_only_retrieves_original_name_once(self):
        graph = FixtureGraph()
        self.assertEqual(
            iris(SimpleQueryOnly(PerceivedEntityLinker(graph)).run("couch")),
            ["urn:wrong", "urn:right"],
        )
        self.assertEqual(graph.retrieval_calls, [("S", "couch", 5)])

    def test_candidate_selection_deduplicates(self):
        graph = FixtureGraph()
        linker = PerceivedEntityLinker(graph, FixtureWordNet())
        condition = SimpleQueryWithCandidateSelection(linker)
        self.assertEqual(
            iris(condition.run("couch")),
            ["urn:wrong", "urn:right", "urn:other"],
        )
        self.assertEqual([x[1] for x in graph.retrieval_calls], ["couch", "sofa"])

    def test_link_counts_are_numeric_descending(self):
        graph = FixtureGraph()
        linker = PerceivedEntityLinker(graph, FixtureWordNet())
        condition = SimpleQueryOrderedByLinkCountWithCandidateSelection(linker)
        self.assertEqual(
            iris(condition.run("couch")),
            ["urn:wrong", "urn:other", "urn:right"],
        )

    def test_disambiguation_uses_class_similarity(self):
        linker = PerceivedEntityLinker(FixtureGraph(), FixtureWordNet())
        condition = SimpleQueryWithCandidateSelectionAndDisambiguation(linker)
        result = condition.run("couch")
        self.assertEqual(iris(result), ["urn:right", "urn:wrong", "urn:other"])
        self.assertEqual(result[0].semantic_score, 1.0)
        self.assertEqual(result[0].class_labels, ("couch",))

    def test_linker_operations_work_independently_of_conditions(self):
        graph = FixtureGraph()
        linker = PerceivedEntityLinker(graph, FixtureWordNet())
        query = SimpleQuery()

        candidates = linker.select_candidates("couch", query)
        self.assertEqual(iris(candidates), ["urn:wrong", "urn:right", "urn:other"])
        self.assertEqual(graph.class_calls, [])

        ranked = linker.disambiguate("couch", candidates)
        self.assertEqual(iris(ranked), ["urn:right", "urn:wrong", "urn:other"])
        self.assertEqual(len(graph.retrieval_calls), 2)
        self.assertEqual(len(graph.class_calls), 3)

    def test_query_only_does_not_initialize_wordnet(self):
        linker = PerceivedEntityLinker(FixtureGraph())
        self.assertIsNone(linker.wordnet)
        linker.query_candidates("couch", SimpleQuery())
        self.assertIsNone(linker.wordnet)

    def test_queries_are_explicit_and_escaped(self):
        for cls in (
            SimpleQuery,
            SimpleQueryOrderedByLinkCount,
            LabelQuery,
            LabelQueryOrderedByLinkCount,
        ):
            query = cls().build('a"b', 5)
            self.assertIn('LIMIT 5', query)
            self.assertIn(r'\"', query)
            self.assertEqual("COUNT(?object)" in query, cls.count_links)
            self.assertEqual("ORDER BY DESC(?linkout)" in query, cls.count_links)
            if cls.count_links:
                self.assertIn("ASC(STR(?entity))", query)
            with self.assertRaises(ValueError):
                cls().build("label", 0)

    def test_graph_adapters_parse_response(self):
        class FixtureClient:
            def execute(self, endpoint, query):
                self.endpoint, self.query = endpoint, query
                if "?classLabel WHERE" in query:
                    bindings = [
                        {"classLabel": {"type": "literal", "value": "furniture"}}
                    ]
                else:
                    bindings = [
                        {
                            "entity": {"type": "uri", "value": "urn:entity"},
                            "linkout": {"type": "literal", "value": "12"},
                        }
                    ]
                return {"results": {"bindings": bindings}}

        for cls, predicates in (
            (Wikidata, "wdt:P31|wdt:P279"),
            (DBpedia, "rdf:type|rdfs:subClassOf"),
            (YAGO, "rdf:type|rdfs:subClassOf"),
        ):
            client = FixtureClient()
            graph = cls(client)
            candidates = graph.retrieve(
                SimpleQueryOrderedByLinkCount(), "couch", 5
            )
            self.assertEqual(candidates[0].link_count, 12)
            self.assertEqual(graph.class_labels("urn:entity", 1), ["furniture"])
            self.assertIn(predicates, client.query)


class ReplayTest(unittest.TestCase):
    def test_live_records_once_then_replay_is_exact(self):
        body = (
            b'{"results":{"bindings":'
            b'[{"entity":{"type":"uri","value":"urn:entity"}}]}}'
        )
        with tempfile.TemporaryDirectory() as directory:
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.read.return_value = body
            live = LiveRecordingClient(directory, "fixture", interval_seconds=0)
            with patch(
                "algorithm.query_client.urlopen", return_value=response
            ) as urlopen:
                first = live.execute("https://example.invalid/sparql", "SELECT fixture")
                second = live.execute(
                    "https://example.invalid/sparql", "SELECT fixture"
                )
                self.assertEqual(urlopen.call_count, 1)
                self.assertEqual(first, second)
            replay = ReplayClient(directory)
            with patch(
                "algorithm.query_client.urlopen",
                side_effect=AssertionError("network"),
            ):
                self.assertEqual(
                    replay.execute("https://example.invalid/sparql", "SELECT fixture"),
                    first,
                )
                with self.assertRaises(QueryFailure):
                    replay.execute("https://example.invalid/sparql", "missing")
            record_path = next(Path(directory).glob("*.json"))
            record = json.loads(record_path.read_text())
            self.assertEqual(record["status"], 200)

    def test_failed_recording_not_a_miss(self):
        with tempfile.TemporaryDirectory() as directory:
            client = ReplayClient(directory)
            client.store.write("https://example.invalid", "query", 429, b'throttled')
            with self.assertRaises(QueryFailure):
                client.execute("https://example.invalid", "query")

    def test_recording_cannot_be_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            client = ReplayClient(directory)
            client.store.write(
                "https://example.invalid", "query", 200,
                b'{"results":{"bindings":[]}}',
            )
            with self.assertRaises(FileExistsError):
                client.store.write("https://example.invalid", "query", 200, b'changed')


class RealWordNetTest(unittest.TestCase):
    @unittest.skipUnless(importlib.util.find_spec("nltk"), "NLTK not installed")
    def test_wordnet31(self):
        from algorithm.wordnet import WordNet

        wordnet = WordNet()
        try:
            names = wordnet.names("couch")
        except LookupError:
            self.skipTest("WordNet 3.1 corpus not installed")
        self.assertIn("couch", names)
        self.assertIn("sofa", names)
        self.assertEqual(wordnet.distance("chair", "chairs"), 1)


if __name__ == "__main__":
    unittest.main()
