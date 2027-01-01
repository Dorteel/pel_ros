"""The four SPARQL retrieval conditions in Table 1."""

import json
from textwrap import dedent


def english_labels(label: str) -> str:
    """Preserve the raw and capitalized name variants of the author queries."""
    label_variants = dict.fromkeys((label, label.capitalize()))
    return " ".join(
        json.dumps(variant, ensure_ascii=False) + "@en"
        for variant in label_variants
    )


def positive_limit(limit: int) -> int:
    if type(limit) is not int or limit < 1:
        raise ValueError("The retrieval limit must be a positive integer.")
    return limit


class SimpleQuery:
    """Retrieve entities having an English literal on any property."""

    name = "S"
    count_links = False

    def build(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
            SELECT DISTINCT ?entity WHERE {{
              VALUES ?label {{ {english_labels(label)} }}
              ?entity ?property ?label .
              FILTER(isIRI(?entity))
            }}
            LIMIT {positive_limit(limit)}"""
        )


class SimpleQueryOrderedByLinkCount:
    """Simple query, ranked by the number of outgoing triples."""

    name = "S_links"
    count_links = True

    def build(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
            SELECT ?entity (COUNT(?object) AS ?linkout) WHERE {{
              {{
                SELECT DISTINCT ?entity WHERE {{
                  VALUES ?label {{ {english_labels(label)} }}
                  ?entity ?property ?label .
                  FILTER(isIRI(?entity))
                }}
              }}
              ?entity ?predicate ?object .
            }}
            GROUP BY ?entity
            ORDER BY DESC(?linkout) ASC(STR(?entity))
            LIMIT {positive_limit(limit)}"""
        )


class LabelQuery:
    """Retrieve entities with the matching English rdfs:label."""

    name = "L"
    count_links = False

    def build(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
            PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>
            SELECT DISTINCT ?entity WHERE {{
              VALUES ?label {{ {english_labels(label)} }}
              ?entity rdfs:label ?label .
              FILTER(isIRI(?entity))
            }}
            LIMIT {positive_limit(limit)}"""
        )


class LabelQueryOrderedByLinkCount:
    """Label query, ranked by the number of outgoing triples."""

    name = "L_links"
    count_links = True

    def build(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
            PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>
            SELECT ?entity (COUNT(?object) AS ?linkout) WHERE {{
              {{
                SELECT DISTINCT ?entity WHERE {{
                  VALUES ?label {{ {english_labels(label)} }}
                  ?entity rdfs:label ?label .
                  FILTER(isIRI(?entity))
                }}
              }}
              ?entity ?predicate ?object .
            }}
            GROUP BY ?entity
            ORDER BY DESC(?linkout) ASC(STR(?entity))
            LIMIT {positive_limit(limit)}"""
        )
