"""Endpoint-specific transport settings for the experiment."""

import json

from algorithm.knowledge_graph import DBpedia, KnowledgeGraph, Wikidata, YAGO, iri_term
from algorithm.queries import LabelQuery, grouped_query, positive_limit
from experiment.historical_queries import (
    HISTORICAL_QUERIES, historical_generic_classes, historical_wikidata_classes,
)


class FlatLabelQuery(LabelQuery):
    """Equivalent label matching without Virtuoso's failing VALUES expression."""

    def select(self, label: str, limit: int) -> str:
        names = dict.fromkeys((label, label.capitalize()))
        patterns = [
            "{ ?entity rdfs:label " + json.dumps(name, ensure_ascii=False) + "@en . }"
            for name in names
        ]
        union = "\n  UNION\n  ".join(patterns)
        return (
            f"SELECT ?entity WHERE {{\n  {union}\n  FILTER(isIRI(?entity))\n}}\n"
            f"GROUP BY ?entity\nLIMIT {positive_limit(limit)}"
        )


class DBpediaWithSmallParentBatches(DBpedia):
    """Use smaller parent requests because DBpedia can return partial results."""

    class_batch_size = 5
    label_candidate_batch_size = 1

    def retrieve_many(self, query, labels: list[str], limit: int):
        if query.name != "L":
            return super().retrieve_many(query, labels, limit)
        # Preserve already recorded standard queries (including checkpoints).
        # New label observations use the flat literal query, not VALUES/UNION
        # subqueries, which are failing with Virtuoso SR549.
        candidates = []
        for label in labels:
            standard = query.build(label, limit)
            recording_store = getattr(self.client, "store", None)
            is_recorded = (
                recording_store is not None
                and recording_store.path(self.endpoint, standard).is_file()
            )
            selected_query = (
                query if (label, standard) in self.candidate_cache or is_recorded
                else FlatLabelQuery()
            )
            candidates.extend(super().retrieve_many(selected_query, [label], limit))
        return candidates

    def class_labels_many(self, iris: list[str], limit: int) -> dict[str, list[str]]:
        class_labels = {}
        for start in range(0, len(iris), self.class_batch_size):
            batch = iris[start:start + self.class_batch_size]
            class_labels.update(super().class_labels_many(batch, limit))
        return class_labels


class WithExplicitPrefixes:
    """Supply standard namespaces for local SPARQL engines."""

    def __init__(self, query, prefixes):
        self.query = query
        self.prefixes = prefixes
        self.name = query.name
        self.count_links = query.count_links

    def build(self, label, limit):
        return self.prefixes + self.query.build(label, limit)


class HistoricalQueries:
    """Use the four original query families and original class lookup syntax."""

    query_style = "historical"
    class_batch_size = 1
    label_candidate_batch_size = 1
    explicit_prefixes = False

    def retrieve_many(self, query, labels: list[str], limit: int):
        query = HISTORICAL_QUERIES[query.name]
        if self.explicit_prefixes:
            query = WithExplicitPrefixes(query, self.class_prefixes)
        candidates = []
        for label in labels:
            candidates.extend(super().retrieve_many(query, [label], limit))
        return candidates

    def class_labels_many(self, iris: list[str], limit: int) -> dict[str, list[str]]:
        iris = list(dict.fromkeys(iris))
        for iri in iris:
            key = (iri, limit)
            if key not in self.class_label_cache:
                builder = (
                    historical_wikidata_classes if self.name == "wikidata"
                    else historical_generic_classes
                )
                query = builder(iri, limit)
                if self.explicit_prefixes:
                    query = self.class_prefixes + query
                response = self.client.execute(self.endpoint, query)
                # OPTIONAL class patterns in the historical query can be unbound.
                labels = [
                    row["classLabel"]["value"]
                    for row in response["results"]["bindings"] if "classLabel" in row
                ]
                if len(labels) > limit:
                    raise ValueError("Class query exceeded its historical limit.")
                self.class_label_cache[key] = labels
        return {iri: list(self.class_label_cache[(iri, limit)]) for iri in iris}


class HistoricalWikidata(HistoricalQueries, Wikidata):
    pass


class BatchedHistoricalQuery:
    """Group the original independently limited queries into one request."""

    def __init__(self, query, prefixes=""):
        self.query = query
        self.name = query.name
        self.count_links = query.count_links
        self.prefixes = prefixes

    def build(self, label, limit):
        return self.prefixes + self.query.build(label, limit)

    def build_batch(self, labels, limit):
        selections = [
            (self.query.build(label, limit), str(index))
            for index, label in enumerate(labels)
        ]
        if self.count_links:
            return grouped_query(
                selections, "?sourceIndex", "?entity ?linkout", self.prefixes,
                order_by="ASC(?sourceIndex) DESC(?linkout) ASC(STR(?entity))",
            )
        return grouped_query(selections, "?sourceIndex", "?entity", self.prefixes)


class BatchedHistoricalWikidata(HistoricalWikidata):
    """Same historical query families, batched for the official QLever backend."""

    historical_batching = True
    class_batch_size = 15
    label_candidate_batch_size = 5

    def retrieve_many(self, query, labels: list[str], limit: int):
        # The base method already separates each name into a cache entry.
        query = BatchedHistoricalQuery(HISTORICAL_QUERIES[query.name])
        return Wikidata.retrieve_many(self, query, labels, limit)

    def class_labels_many(self, iris: list[str], limit: int) -> dict[str, list[str]]:
        iris = list(dict.fromkeys(iris))
        missing = [iri for iri in iris if (iri, limit) not in self.class_label_cache]
        for offset in range(0, len(missing), self.class_batch_size):
            batch = missing[offset:offset + self.class_batch_size]
            groups = {iri: [] for iri in batch}
            if len(batch) == 1:
                query = historical_wikidata_classes(batch[0], limit)
            else:
                selections = [
                    (historical_wikidata_classes(iri, limit), str(index))
                    for index, iri in enumerate(batch)
                ]
                query = grouped_query(
                    selections, "?sourceIndex", "?entity ?class ?classLabel"
                )
            response = self.client.execute(self.endpoint, query)
            for row in response["results"]["bindings"]:
                index = 0 if len(batch) == 1 else int(row["sourceIndex"]["value"])
                if not 0 <= index < len(batch) or row["entity"]["value"] != batch[index]:
                    raise ValueError("Invalid historical class batch group.")
                if "classLabel" in row:
                    groups[batch[index]].append(row["classLabel"]["value"])
            for iri, labels in groups.items():
                if len(labels) > limit:
                    raise ValueError("Class query exceeded its historical per-entity limit.")
                self.class_label_cache[(iri, limit)] = labels
        return {iri: list(self.class_label_cache[(iri, limit)]) for iri in iris}


class HistoricalDBpedia(HistoricalQueries, DBpedia):
    pass


class HistoricalYAGO(HistoricalQueries, YAGO):
    pass


class LocalHistoricalDBpedia(HistoricalDBpedia):
    explicit_prefixes = True


class LocalHistoricalYAGO(HistoricalYAGO):
    explicit_prefixes = True


class DeterministicParentSelection:
    """Preserve instance-before-subclass fallback and choose one English label deterministically."""

    historical_batching = True
    deterministic_parent_selection = True
    class_batch_size = 25
    label_candidate_batch_size = 5

    @property
    def parent_relations(self):
        if self.name == "wikidata":
            return (
                "http://www.wikidata.org/prop/direct/P31",
                "http://www.wikidata.org/prop/direct/P279",
            )
        return (
            "http://www.w3.org/1999/02/22-rdf-syntax-ns#type",
            "http://www.w3.org/2000/01/rdf-schema#subClassOf",
        )

    def retrieve_many(self, query, labels: list[str], limit: int):
        prefixes = self.class_prefixes if self.explicit_prefixes else ""
        query = BatchedHistoricalQuery(HISTORICAL_QUERIES[query.name], prefixes)
        return KnowledgeGraph.retrieve_many(self, query, labels, limit)

    def class_labels_many(self, iris: list[str], limit: int) -> dict[str, list[str]]:
        if limit != 1:
            raise ValueError("Deterministic parent selection requires class_limit=1.")
        iris = list(dict.fromkeys(iris))
        missing = [iri for iri in iris if (iri, limit) not in self.class_label_cache]
        instance, subclass = self.parent_relations
        for offset in range(0, len(missing), self.class_batch_size):
            batch = missing[offset:offset + self.class_batch_size]
            entity_values = " ".join(iri_term(iri) for iri in batch)
            relation_values = " ".join(iri_term(relation) for relation in self.parent_relations)
            query = (
                self.class_prefixes
                + "SELECT ?entity ?relation (MIN(STR(?classLabel)) AS ?chosenLabel) WHERE {\n"
                + f"  VALUES ?entity {{ {entity_values} }}\n"
                + f"  VALUES ?relation {{ {relation_values} }}\n"
                + "  ?entity ?relation ?class .\n"
                + "  ?class rdfs:label ?classLabel .\n"
                + "  FILTER(LANG(?classLabel) = 'en')\n"
                + "}\nGROUP BY ?entity ?relation"
            )
            response = self.client.execute(self.endpoint, query)
            groups = {iri: {} for iri in batch}
            for row in response["results"]["bindings"]:
                iri = row["entity"]["value"]
                relation = row["relation"]["value"]
                if iri not in groups or relation not in self.parent_relations:
                    raise ValueError("Invalid deterministic parent group.")
                if relation in groups[iri] or "chosenLabel" not in row:
                    raise ValueError("Expected one bound label per entity and parent relation.")
                groups[iri][relation] = row["chosenLabel"]["value"]
            for iri, labels in groups.items():
                selected = labels.get(instance, labels.get(subclass))
                self.class_label_cache[(iri, limit)] = [] if selected is None else [selected]
        return {iri: list(self.class_label_cache[(iri, limit)]) for iri in iris}


class DeterministicHistoricalWikidata(DeterministicParentSelection, HistoricalWikidata):
    pass


class DeterministicHistoricalDBpedia(DeterministicParentSelection, LocalHistoricalDBpedia):
    pass


class DeterministicHistoricalYAGO(DeterministicParentSelection, LocalHistoricalYAGO):
    pass


def graph_metadata(graph) -> dict:
    return {
        "name": graph.name,
        "endpoint": graph.endpoint,
        "query_style": getattr(graph, "query_style", "corrected"),
        "class_batch_size": getattr(graph, "class_batch_size", None),
        "label_candidate_batch_size": getattr(graph, "label_candidate_batch_size", None),
        "label_candidate_syntax": (
            "historical_grouped_subqueries_explicit_prefixes"
            if getattr(graph, "historical_batching", False) and getattr(graph, "explicit_prefixes", False)
            else "historical_grouped_subqueries" if getattr(graph, "historical_batching", False)
            else "historical_explicit_prefixes" if getattr(graph, "explicit_prefixes", False)
            else "historical_exact" if isinstance(graph, HistoricalQueries)
            else "flat_literal_union" if isinstance(graph, DBpediaWithSmallParentBatches)
            else "standard"
        ),
        **({"parent_selection": "instance_first_min_english_label"}
           if getattr(graph, "deterministic_parent_selection", False) else {}),
    }
