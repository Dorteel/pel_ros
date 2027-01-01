"""The three mapping processes and twelve explicit experiment conditions."""

from dataclasses import replace

from .queries import (
    SimpleQuery,
    SimpleQueryOrderedByLinkCount,
    LabelQuery,
    LabelQueryOrderedByLinkCount,
    positive_limit,
)
from .wordnet import WordNet


class QueryOnly:
    """Query the perceived label directly, without selection/disambiguation."""

    query = None

    def __init__(self, graph, retrieval_limit: int = 5):
        self.graph = graph
        self.retrieval_limit = positive_limit(retrieval_limit)

    def run(self, label: str):
        return self.graph.retrieve(self.query, label, self.retrieval_limit)


class CandidateSelection(QueryOnly):
    """Algorithm 1: select alternative names and retrieve candidate entities."""

    def __init__(
        self,
        graph,
        wordnet=None,
        name_limit: int = 5,
        retrieval_limit: int = 5,
    ):
        super().__init__(graph, retrieval_limit)
        self.wordnet = WordNet() if wordnet is None else wordnet
        self.name_limit = positive_limit(name_limit)

    def select_names(self, label: str) -> list[str]:
        candidate_names = self.wordnet.names(label)
        candidate_names.sort(
            key=lambda name: (self.wordnet.distance(label, name), name)
        )
        return candidate_names[:self.name_limit]

    def run(self, label: str):
        candidates = []
        for name in self.select_names(label):
            candidates.extend(
                self.graph.retrieve(self.query, name, self.retrieval_limit)
            )

        # In link-count conditions, pool the retrieved lists by numeric link count.
        if self.query.count_links:
            candidates.sort(
                key=lambda candidate: (-candidate.link_count, candidate.iri)
            )

        # Keep the first occurrence of each entity, in final candidate order.
        unique_candidates = []
        seen_iris = set()
        for candidate in candidates:
            if candidate.iri not in seen_iris:
                unique_candidates.append(candidate)
                seen_iris.add(candidate.iri)

        return unique_candidates


class CandidateSelectionAndDisambiguation(CandidateSelection):
    """Algorithm 2: select candidates, then rank them by class similarity."""

    def __init__(
        self,
        graph,
        wordnet=None,
        name_limit: int = 5,
        retrieval_limit: int = 5,
        class_limit: int = 1,
    ):
        super().__init__(graph, wordnet, name_limit, retrieval_limit)
        self.class_limit = positive_limit(class_limit)

    def run(self, label: str):
        candidates = super().run(label)
        label_synsets = self.wordnet.synsets(label)
        scored_candidates = []

        for candidate in candidates:
            class_labels = self.graph.class_labels(candidate.iri, self.class_limit)
            highest_similarity = 0.0

            for class_label in class_labels:
                for class_synset in self.wordnet.synsets(class_label):
                    for label_synset in label_synsets:
                        similarity = (
                            class_synset.path_similarity(label_synset) or 0.0
                        )
                        highest_similarity = max(highest_similarity, similarity)

            scored_candidates.append(
                replace(
                    candidate,
                    class_labels=tuple(class_labels),
                    semantic_score=highest_similarity,
                )
            )

        # Stable ties preserve the CandidateSelection ranking.
        scored_candidates.sort(key=lambda candidate: -candidate.semantic_score)
        return scored_candidates


# Every Table 1 condition is a named class. These classes contain no duplicated
# algorithm logic: they select the relevant query and mapping process.
# The name field retains the paper identifier.


class SimpleQueryOnly(QueryOnly):
    name = "S|fq"
    query = SimpleQuery()


class SimpleQueryWithCandidateSelection(CandidateSelection):
    name = "S|fc"
    query = SimpleQuery()


class SimpleQueryWithCandidateSelectionAndDisambiguation(
    CandidateSelectionAndDisambiguation
):
    name = "S|fc+fd"
    query = SimpleQuery()


class SimpleQueryOrderedByLinkCountOnly(QueryOnly):
    name = "S_links|fq"
    query = SimpleQueryOrderedByLinkCount()


class SimpleQueryOrderedByLinkCountWithCandidateSelection(CandidateSelection):
    name = "S_links|fc"
    query = SimpleQueryOrderedByLinkCount()


class SimpleQueryOrderedByLinkCountWithCandidateSelectionAndDisambiguation(
    CandidateSelectionAndDisambiguation
):
    name = "S_links|fc+fd"
    query = SimpleQueryOrderedByLinkCount()


class LabelQueryOnly(QueryOnly):
    name = "L|fq"
    query = LabelQuery()


class LabelQueryWithCandidateSelection(CandidateSelection):
    name = "L|fc"
    query = LabelQuery()


class LabelQueryWithCandidateSelectionAndDisambiguation(
    CandidateSelectionAndDisambiguation
):
    name = "L|fc+fd"
    query = LabelQuery()


class LabelQueryOrderedByLinkCountOnly(QueryOnly):
    name = "L_links|fq"
    query = LabelQueryOrderedByLinkCount()


class LabelQueryOrderedByLinkCountWithCandidateSelection(CandidateSelection):
    name = "L_links|fc"
    query = LabelQueryOrderedByLinkCount()


class LabelQueryOrderedByLinkCountWithCandidateSelectionAndDisambiguation(
    CandidateSelectionAndDisambiguation
):
    name = "L_links|fc+fd"
    query = LabelQueryOrderedByLinkCount()


CONDITIONS = (
    SimpleQueryOnly,
    SimpleQueryWithCandidateSelection,
    SimpleQueryWithCandidateSelectionAndDisambiguation,
    SimpleQueryOrderedByLinkCountOnly,
    SimpleQueryOrderedByLinkCountWithCandidateSelection,
    SimpleQueryOrderedByLinkCountWithCandidateSelectionAndDisambiguation,
    LabelQueryOnly,
    LabelQueryWithCandidateSelection,
    LabelQueryWithCandidateSelectionAndDisambiguation,
    LabelQueryOrderedByLinkCountOnly,
    LabelQueryOrderedByLinkCountWithCandidateSelection,
    LabelQueryOrderedByLinkCountWithCandidateSelectionAndDisambiguation,
)
