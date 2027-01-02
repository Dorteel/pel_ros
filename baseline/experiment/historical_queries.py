"""Original query definitions from the author's pinned 2024 PEL source.

The literal queries retain their historical counting and ranking semantics.
Only input escaping and positive limits are checked.
"""

import json

from algorithm.knowledge_graph import iri_term
from algorithm.queries import positive_limit


def escape_label(label: str) -> str:
    return json.dumps(label, ensure_ascii=False)[1:-1]


class HistoricalSimpleQuery:
    name = "S"
    count_links = False

    def build(self, label: str, limit: int) -> str:
        return """
    SELECT ?entity
    WHERE {{
    {{
      ?entity ?prop "{}"@en.
    }}
      UNION
      {{
        ?entity ?prop "{}"@en.
      }}
    }}
    GROUP BY ?entity
    LIMIT {}
    """.format(
            escape_label(label), escape_label(label.capitalize()), positive_limit(limit)
        )


class HistoricalSimpleQueryOrderedByLinkCount:
    name = "S_links"
    count_links = True

    def build(self, label: str, limit: int) -> str:
        return """
    SELECT DISTINCT ?entity (COUNT(?s) as ?linkout)
    WHERE {{
    {{
      ?entity ?prop "{}"@en.
      ?entity ?p ?s .
    }}
      UNION
      {{
        ?entity ?prop "{}"@en.
        ?entity ?p ?s .
      }}
    }}
    GROUP BY ?entity
    ORDER BY DESC(?linkout)
    LIMIT {}
    """.format(
            escape_label(label), escape_label(label.capitalize()), positive_limit(limit)
        )


class HistoricalLabelQuery:
    name = "L"
    count_links = False

    def build(self, label: str, limit: int) -> str:
        return """
    SELECT ?entity
    WHERE {{
    {{
      ?entity rdfs:label "{}"@en.
    }}
      UNION
      {{
        ?entity rdfs:label "{}"@en.
      }}
    }}
    GROUP BY ?entity
    LIMIT {}
    """.format(
            escape_label(label), escape_label(label.capitalize()), positive_limit(limit)
        )


class HistoricalLabelQueryOrderedByLinkCount:
    name = "L_links"
    count_links = True

    def build(self, label: str, limit: int) -> str:
        return """
    SELECT ?entity (COUNT(?s) as ?linkout)
    WHERE {{
    {{
      ?entity rdfs:label "{}"@en.
      ?entity ?p ?s .
    }}
      UNION
      {{
        ?entity rdfs:label "{}"@en.
        ?entity ?p ?s .
      }}
    }}
    GROUP BY ?entity
    ORDER BY DESC(?linkout)
    LIMIT {}
    """.format(
            escape_label(label), escape_label(label.capitalize()), positive_limit(limit)
        )


HISTORICAL_QUERIES = {
    "S": HistoricalSimpleQuery(),
    "S_links": HistoricalSimpleQueryOrderedByLinkCount(),
    "L": HistoricalLabelQuery(),
    "L_links": HistoricalLabelQueryOrderedByLinkCount(),
}


def historical_wikidata_classes(iri: str, limit: int) -> str:
    return """
    SELECT ?entity ?class ?classLabel
    WHERE {{
      VALUES ?entity {{ <{}> }}
    
      # Direct instance of relationship
      OPTIONAL {{
        ?entity wdt:P31 ?class.
        ?class rdfs:label ?classLabel.
        FILTER(LANG(?classLabel) = 'en')
      }}

      # Direct subclass of relationship
      OPTIONAL {{
        ?entity wdt:P279 ?class.
        ?class rdfs:label ?classLabel.
        FILTER(LANG(?classLabel) = 'en')
      }}
    }}
    LIMIT {}
    """.format(
        iri_term(iri)[1:-1], positive_limit(limit)
    )


def historical_generic_classes(iri: str, limit: int) -> str:
    return """
    SELECT ?entity ?class ?classLabel
    WHERE {{
    VALUES ?entity {{ <{}> }}
    
    # Direct rdf:type relationship
    OPTIONAL {{
        ?entity rdf:type ?class.
        ?class rdfs:label ?classLabel.
        FILTER(LANG(?classLabel) = 'en')
      }}

    # Direct rdfs:subClassOf relationship
    OPTIONAL {{
        ?entity rdfs:subClassOf ?class.
        ?class rdfs:label ?classLabel.
        FILTER(LANG(?classLabel) = 'en')
      }}
    }}
    LIMIT {}
    """.format(
        iri_term(iri)[1:-1], positive_limit(limit)
    )
