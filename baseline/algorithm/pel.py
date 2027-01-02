"""Perceived-entity linking, independent of the experiment conditions."""

from dataclasses import replace

from .knowledge_graph import Candidate
from .queries import positive_limit
from .wordnet import WordNet


class PerceivedEntityLinker:
    """Link perceived labels to knowledge-graph entities."""

    def __init__(
        self,
        graph,
        wordnet=None,
        name_limit: int = 5,
        retrieval_limit: int = 5,
        class_limit: int = 1,
    ):
        self.graph = graph
        self.wordnet = wordnet
        self.name_limit = positive_limit(name_limit)
        self.retrieval_limit = positive_limit(retrieval_limit)
        self.class_limit = positive_limit(class_limit)

    def _get_wordnet(self):
        # Query-only conditions do not require WordNet.
        if self.wordnet is None:
            self.wordnet = WordNet()
        return self.wordnet

    def query_candidates(self, label: str, query) -> list[Candidate]:
        """Retrieve entities for the original perceived label."""
        return self.graph.retrieve(query, label, self.retrieval_limit)

    def select_names(self, label: str) -> list[str]:
        """Find alternative names, closest spellings first."""
        wordnet = self._get_wordnet()
        candidate_names = wordnet.names(label)
        candidate_names.sort(
            key=lambda name: (wordnet.distance(label, name), name)
        )
        return candidate_names[:self.name_limit]

    def select_candidates(self, label: str, query) -> list[Candidate]:
        """Algorithm 1: retrieve, pool and deduplicate candidates."""
        names = self.select_names(label)
        candidates = self.graph.retrieve_many(query, names, self.retrieval_limit)

        # In link-count conditions, pool the retrieved lists by numeric link count.
        if query.count_links:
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

    def disambiguate(
        self, label: str, candidates: list[Candidate]
    ) -> list[Candidate]:
        """Algorithm 2: rank given candidates by class similarity."""
        wordnet = self._get_wordnet()
        label_synsets = wordnet.synsets(label)
        class_labels_by_entity = self.graph.class_labels_many(
            [candidate.iri for candidate in candidates], self.class_limit
        )
        scored_candidates = []

        for candidate in candidates:
            class_labels = class_labels_by_entity[candidate.iri]
            highest_similarity = 0.0

            for class_label in class_labels:
                for class_synset in wordnet.synsets(class_label):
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

        # Stable ties preserve the original candidate ranking.
        scored_candidates.sort(key=lambda candidate: -candidate.semantic_score)
        return scored_candidates

