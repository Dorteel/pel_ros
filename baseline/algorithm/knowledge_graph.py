"""The graph interface used by every condition."""

from dataclasses import dataclass
from textwrap import dedent
from urllib.parse import urlsplit

from .queries import grouped_query, positive_limit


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
    class_prefixes = (
        "PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>\n"
        "PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>\n"
        "PREFIX wdt: <http://www.wikidata.org/prop/direct/>\n"
    )

    def __init__(self, client, endpoint: str, class_predicates: str):
        self.client = client
        self.endpoint = endpoint
        self.class_predicates = class_predicates
        # Share the first observation of each name and entity across conditions.
        self.candidate_cache = {}
        self.class_label_cache = {}

    def _candidate(self, binding, label: str, query) -> Candidate:
        entity = binding["entity"]
        if entity["type"] != "uri":
            raise ValueError("A candidate must be an entity IRI.")
        link_count = (
            int(binding["linkout"]["value"]) if query.count_links else None
        )
        if link_count is not None and link_count < 0:
            raise ValueError("Link counts must be nonnegative.")
        return Candidate(entity["value"], label, link_count)

    def retrieve(self, query, label: str, limit: int) -> list[Candidate]:
        return self.retrieve_many(query, [label], limit)

    def retrieve_many(self, query, labels: list[str], limit: int) -> list[Candidate]:
        """Retrieve all uncached names using at most one HTTP request."""
        positive_limit(limit)
        labels = list(dict.fromkeys(labels))
        keys = {label: (label, query.build(label, limit)) for label in labels}
        missing = [label for label in labels if keys[label] not in self.candidate_cache]
        if missing:
            groups = [[] for _ in missing]
            if len(missing) == 1:
                request = keys[missing[0]][1]
            else:
                request = query.build_batch(missing, limit)
            response = self.client.execute(self.endpoint, request)

            for binding in response["results"]["bindings"]:
                index = 0 if len(missing) == 1 else int(binding["sourceIndex"]["value"])
                if not 0 <= index < len(missing):
                    raise ValueError("Invalid candidate batch group.")
                groups[index].append(self._candidate(binding, missing[index], query))

            for label, candidates in zip(missing, groups):
                if len(candidates) > limit:
                    raise ValueError("Candidate batch exceeded its per-name limit.")
                self.candidate_cache[keys[label]] = candidates

        return [
            candidate
            for label in labels
            for candidate in self.candidate_cache[keys[label]]
        ]

    def _class_select(self, iri: str, limit: int) -> str:
        return dedent(
            f"""\
            SELECT DISTINCT ?class ?classLabel WHERE {{
              {iri_term(iri)} ({self.class_predicates}) ?class .
              ?class rdfs:label ?classLabel .
              FILTER(LANGMATCHES(LANG(?classLabel), "en"))
            }}
            ORDER BY ASC(STR(?class)) ASC(STR(?classLabel))
            LIMIT {positive_limit(limit)}"""
        )

    def class_labels(self, iri: str, limit: int) -> list[str]:
        return self.class_labels_many([iri], limit)[iri]

    def class_labels_many(self, iris: list[str], limit: int) -> dict[str, list[str]]:
        """Retrieve the classes of all uncached entities in one HTTP request."""
        positive_limit(limit)
        iris = list(dict.fromkeys(iris))
        missing = [iri for iri in iris if (iri, limit) not in self.class_label_cache]
        if missing:
            groups = {iri: [] for iri in missing}
            if len(missing) == 1:
                query = self.class_prefixes + self._class_select(missing[0], limit)
            else:
                query = grouped_query(
                    [(self._class_select(iri, limit), iri_term(iri)) for iri in missing],
                    "?entity", "?class ?classLabel", self.class_prefixes,
                    "ASC(STR(?entity)) ASC(STR(?class)) ASC(STR(?classLabel))",
                )
            response = self.client.execute(self.endpoint, query)
            for binding in response["results"]["bindings"]:
                iri = missing[0] if len(missing) == 1 else binding["entity"]["value"]
                if iri not in groups:
                    raise ValueError("Invalid class batch group.")
                groups[iri].append(binding["classLabel"]["value"])
            for iri, labels in groups.items():
                if len(labels) > limit:
                    raise ValueError("Class batch exceeded its per-entity limit.")
                self.class_label_cache[(iri, limit)] = labels

        return {iri: list(self.class_label_cache[(iri, limit)]) for iri in iris}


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
