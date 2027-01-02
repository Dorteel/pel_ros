# Algorithm checkpoint

The twelve condition classes in `../experiment/conditions.py` compose the four query
conditions (S, S_links, L, L_links) and three mapping processes (fq, fc, fc+fd)
from Table 1 of the ISWC 2024 paper. Use the same classes with any of the three
target graphs. A condition accepts a perceived **label**, not ground truth, and
returns an ordered list of Candidate objects (entity IRI and recorded scores).
It does not evaluate hits or make experimental claims.

## Reading order

1. `queries.py`: four literal query classes: `SimpleQuery` (S),
   `SimpleQueryOrderedByLinkCount` (S_links), `LabelQuery` (L), and
   `LabelQueryOrderedByLinkCount` (L_links).
2. `knowledge_graph.py`: graph adapters, retrieval, class labels.
3. `wordnet.py`: lexical access (WordNet 3.1 nouns).
4. `pel.py`: `PerceivedEntityLinker`, with independent querying, candidate
   selection, and disambiguation methods.
5. `../experiment/conditions.py`: `QueryOnly` (fq), `CandidateSelection` (fc),
   `CandidateSelectionAndDisambiguation` (fc+fd), then their twelve named
   combinations with the four query types. The `name` attributes retain the
   paper identifiers for reporting.
6. `query_client.py`: exact query/response capture and strict offline replay.

A condition takes a `PerceivedEntityLinker` rather than implementing any
algorithm itself. Configure the linker once for a graph and reuse it across
conditions, for example:

```python
from algorithm.pel import PerceivedEntityLinker
from experiment.conditions import SimpleQueryWithCandidateSelection

linker = PerceivedEntityLinker(graph)
condition = SimpleQueryWithCandidateSelection(linker)
ranking = condition.run("couch")
```

## Intentional design choices

This is a clean, paper-directed baseline, not a byte-for-byte reconstruction of
the original implementation. The recovered author code and old results remain
untouched. Differences and choices are explicit:

- Defaults are five alternative names, five results per query and one class
  label per candidate, from the recovered 2024 VG configuration. They are
  constructor parameters; later each run must record them.
- Use the original raw/capitalized spelling variants and match English labels.
  The link queries count outgoing triples of each distinct matched entity;
  when counting, do not multiply counts by the number of matched labels.
  Link-count queries use a numeric descending sort with IRI as tie-breaker.
  Unordered S/L preserve the endpoint's observed order within each name group;
  batching can change the endpoint's arbitrary subset compared with separate
  unordered queries.
- Use WordNet 3.1 nouns and the original lookup forms; the raw label is also
  a candidate name. Rank names by edit distance before taking the first five,
  with the name as tie-breaker. This deliberately does not reproduce the
  author's unordered-set-before-slice bug.
- Alternative names are requested in one SPARQL UNION of independently limited
  subqueries. Candidate and class observations are cached per graph, name/query
  and entity/class limit, so conditions share the original observation. The
  disambiguation stage requests all uncached candidate parents in one batch.
  A global LIMIT would have changed the meaning of the experiment.
- Pool candidates, using numeric descending link counts for S_links/L_links.
  Keep each IRI once in its final position. This differs from the original's
  ascending string sort and duplicate rows.
- Disambiguation follows the paper's maximum similarity over class and label
  synsets. It differs from the author's first-label-sense implementation.
  Equal scores preserve candidate-selection order. Class-label ties use the
  class IRI then label.
- Replay requires the exact recorded endpoint and query. Missing or failed
  recordings raise QueryFailure, not an empty ranking. The live client reuses
  identical observations within a recording folder, records raw responses,
  and never suppresses errors. The low-level client defaults to
  one request/minute per endpoint; bounded pilots can explicitly set a shorter
  interval (minimum 0.5 seconds). Long batches use POST. Record response headers
  and reject [DBpedia partial results](https://www.dbpedia.org/resources/sparql/)
  even when the endpoint returns HTTP 200. The experiment wraps the client
  with bounded transient retries and recording of each attempt.
- Graph endpoint versions and availability are run-time dependencies. A new
  live acquisition is not the 2024 measurement.

Source: [paper, Algorithms 1–2 and Section 5](https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf).
Historical discrepancies are documented in the existing research branch.

Offline tests from the baseline directory: `./test.sh`. With NLTK 3.8.1 and
WordNet 3.1 installed, use `PYTHON=/path/to/python NLTK_DATA=/path/to/corpora ./test.sh`
for the additional real-corpus test. Tests use synthetic responses only; they
are not experimental measurements.
