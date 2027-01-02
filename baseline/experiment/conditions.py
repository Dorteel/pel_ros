"""The three mapping processes and twelve explicit experiment conditions."""

from algorithm.pel import PerceivedEntityLinker
from algorithm.queries import (
    SimpleQuery,
    SimpleQueryOrderedByLinkCount,
    LabelQuery,
    LabelQueryOrderedByLinkCount,
)


class QueryOnly:
    """Query the perceived label directly."""

    query = None

    def __init__(self, linker: PerceivedEntityLinker):
        self.linker = linker

    def run(self, label: str):
        return self.linker.query_candidates(label, self.query)


class CandidateSelection(QueryOnly):
    """Use candidate selection without disambiguation."""

    def run(self, label: str):
        return self.linker.select_candidates(label, self.query)


class CandidateSelectionAndDisambiguation(CandidateSelection):
    """Use candidate selection followed by disambiguation."""

    def run(self, label: str):
        candidates = self.linker.select_candidates(label, self.query)
        return self.linker.disambiguate(label, candidates)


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
