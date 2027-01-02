"""The four SPARQL retrieval conditions in Table 1."""

import json
from textwrap import dedent, indent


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


def grouped_query(
    selections: list[tuple[str, str]],
    group_variable: str,
    result_variables: str,
    prefixes: str = "",
    order_by: str = "",
) -> str:
    """Union independently limited subqueries, tagging each result group."""
    if not selections:
        raise ValueError("A batch query requires at least one group.")
    branches = []
    for select, group_term in selections:
        branches.append(
            "{\n  {\n" + indent(select, "    ") + "\n  }\n"
            + f"  BIND({group_term} AS {group_variable})\n}}"
        )
    union = indent("\nUNION\n".join(branches), "  ")
    query = (
        prefixes + f"SELECT {group_variable} {result_variables} WHERE {{\n"
        + union + "\n}"
    )
    return query + ("\nORDER BY " + order_by if order_by else "")


class RetrievalQuery:
    prefixes = ""

    def build(self, label: str, limit: int) -> str:
        return self.prefixes + self.select(label, limit)

    def build_batch(self, labels: list[str], limit: int) -> str:
        """Keep the same LIMIT independently for every requested name."""
        selections = [
            (self.select(label, limit), str(index))
            for index, label in enumerate(labels)
        ]
        if self.count_links:
            return grouped_query(
                selections, "?sourceIndex", "?entity ?linkout", self.prefixes,
                "ASC(?sourceIndex) DESC(?linkout) ASC(STR(?entity))",
            )
        return grouped_query(selections, "?sourceIndex", "?entity", self.prefixes)


class SimpleQuery(RetrievalQuery):
    """Retrieve entities having an English literal on any property."""

    name = "S"
    count_links = False

    def select(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
            SELECT DISTINCT ?entity WHERE {{
              VALUES ?label {{ {english_labels(label)} }}
              ?entity ?property ?label .
              FILTER(isIRI(?entity))
            }}
            LIMIT {positive_limit(limit)}"""
        )


class SimpleQueryOrderedByLinkCount(RetrievalQuery):
    """Simple query, ranked by the number of outgoing triples."""

    name = "S_links"
    count_links = True

    def select(self, label: str, limit: int) -> str:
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


class LabelQuery(RetrievalQuery):
    """Retrieve entities with the matching English rdfs:label."""

    name = "L"
    prefixes = "PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>\n"
    count_links = False

    def select(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
            SELECT DISTINCT ?entity WHERE {{
              VALUES ?label {{ {english_labels(label)} }}
              ?entity rdfs:label ?label .
              FILTER(isIRI(?entity))
            }}
            LIMIT {positive_limit(limit)}"""
        )


class LabelQueryOrderedByLinkCount(RetrievalQuery):
    """Label query, ranked by the number of outgoing triples."""

    name = "L_links"
    prefixes = "PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>\n"
    count_links = True

    def select(self, label: str, limit: int) -> str:
        return dedent(
            f"""\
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
