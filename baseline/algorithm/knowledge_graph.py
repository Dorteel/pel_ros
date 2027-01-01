"""The graph interface used by every condition."""

from dataclasses import dataclass
from textwrap import dedent
from urllib.parse import urlsplit

from .queries import positive_limit


@dataclass(frozen=True)
class Candidate:
    iri: str
    source_name: str
    link_count: int | None = None
    class_labels: tuple[str, ...] = ()
    semantic_score: float | None = None


def iri_term(value: str) -> str:
    if not value or not urlsplit(value).scheme:
        raise ValueError("Expected an absolute entity IRI.")
    if any(
        character.isspace() or character in '<>"{}|^\x60\\'
        for character in value
    ):
        raise ValueError("Invalid character in entity IRI.")
    return "<" + value + ">"


class KnowledgeGraph:
    def __init__(self, client, endpoint: str, class_predicates: str):
        self.client = client
        self.endpoint = endpoint
        self.class_predicates = class_predicates

    def retrieve(self, query, label: str, limit: int) -> list[Candidate]:
        response = self.client.execute(self.endpoint, query.build(label, limit))
        candidates = []
        for binding in response["results"]["bindings"]:
            entity = binding["entity"]
            if entity["type"] != "uri":
                raise ValueError("A candidate must be an entity IRI.")
            link_count = (
                int(binding["linkout"]["value"]) if query.count_links else None
            )
            if link_count is not None and link_count < 0:
                raise ValueError("Link counts must be nonnegative.")
            candidates.append(Candidate(entity["value"], label, link_count))
        return candidates

    def class_labels(self, iri: str, limit: int) -> list[str]:
        query = dedent(
            f"""\
            PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
            PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>
            PREFIX wdt: <http://www.wikidata.org/prop/direct/>
            SELECT DISTINCT ?class ?classLabel WHERE {{
              {iri_term(iri)} ({self.class_predicates}) ?class .
              ?class rdfs:label ?classLabel .
              FILTER(LANGMATCHES(LANG(?classLabel), "en"))
            }}
            ORDER BY ASC(STR(?class)) ASC(STR(?classLabel))
            LIMIT {positive_limit(limit)}"""
        )
        response = self.client.execute(self.endpoint, query)
        return [
            binding["classLabel"]["value"]
            for binding in response["results"]["bindings"]
        ]


class Wikidata(KnowledgeGraph):
    name = "wikidata"

    def __init__(self, client, endpoint="https://query.wikidata.org/sparql"):
        super().__init__(client, endpoint, "wdt:P31|wdt:P279")


class DBpedia(KnowledgeGraph):
    name = "dbpedia"

    def __init__(self, client, endpoint="https://dbpedia.org/sparql"):
        super().__init__(client, endpoint, "rdf:type|rdfs:subClassOf")


class YAGO(KnowledgeGraph):
    name = "yago"

    def __init__(self, client, endpoint="https://yago-knowledge.org/sparql/query"):
        super().__init__(client, endpoint, "rdf:type|rdfs:subClassOf")
