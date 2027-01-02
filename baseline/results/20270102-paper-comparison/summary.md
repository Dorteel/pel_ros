# PEL experiment comparison

**6/6 graph/dataset groups evaluated completely.** All missing metrics below are explicitly marked, not treated as incorrect links.

## Coverage and provenance

| Dataset | Knowledge graph | Valid / planned rankings | Failed | Pending | Acquisition |
|---|---|---:|---:|---:|---|
| MS COCO | Wikidata | 960 / 960 | 0 | 0 | Official live Wikidata v2 |
| MS COCO | DBpedia | 960 / 960 | 0 | 0 | DBpedia 2022-12 (DICE archived Turtle) (IRI syntax repaired) |
| MS COCO | YAGO | 960 / 960 | 0 | 0 | YAGO 4.6 |
| Visual Genome | Wikidata | 28,788 / 28,788 | 0 | 0 | Official live Wikidata v2 |
| Visual Genome | DBpedia | 28,788 / 28,788 | 0 | 0 | DBpedia 2022-12 (DICE archived Turtle) (IRI syntax repaired) |
| Visual Genome | YAGO | 28,788 / 28,788 | 0 | 0 | YAGO 4.6 |

## Best Hit@1, Hit@3 and Hit@5 by graph and dataset

Select the largest value within the twelve conditions for each metric. Tied conditions are retained; incomplete updated groups are not ranked.

| Dataset | Graph | Metric | Published best (printed) | Updated best |
|---|---|---|---|---|
| MS COCO | Wikidata | @1 | 0.69 (L/fc, L/fc+fd) | 0.61 (S_links/fq, L_links/fq) |
| MS COCO | Wikidata | @3 | 0.94 (S_links/fq, S_links/fc+fd) | 0.88 (S_links/fq) |
| MS COCO | Wikidata | @5 | 0.97 (S_links/fc+fd) | 0.94 (S_links/fq) |
| MS COCO | DBpedia | @1 | 0.84 (L_links/fq, L_links/fc+fd) | 0.84 (L_links/fq) |
| MS COCO | DBpedia | @3 | 0.88 (L/fc+fd, L_links/fc+fd) | 0.93 (L_links/fc) |
| MS COCO | DBpedia | @5 | 0.88 (L/fc+fd, L_links/fc+fd) | 0.93 (L/fc+fd, L_links/fc, L_links/fc+fd) |
| MS COCO | YAGO | @1 | 0.71 (S_links/fq, S_links/fc+fd) | 0.58 (S_links/fq) |
| MS COCO | YAGO | @3 | 0.78 (S_links/fq, S_links/fc+fd) | 0.63 (S_links/fc) |
| MS COCO | YAGO | @5 | 0.80 (S_links/fc, S_links/fc+fd) | 0.64 (S_links/fc) |
| Visual Genome | Wikidata | @1 | 0.45 (L/fc) | 0.38 (L_links/fc+fd) |
| Visual Genome | Wikidata | @3 | 0.52 (L/fc) | 0.61 (L_links/fc) |
| Visual Genome | Wikidata | @5 | 0.68 (L_links/fq) | 0.71 (S_links/fc) |
| Visual Genome | DBpedia | @1 | 0.51 (L/fc+fd) | 0.58 (L_links/fc) |
| Visual Genome | DBpedia | @3 | 0.63 (L_links/fq) | 0.69 (L_links/fc) |
| Visual Genome | DBpedia | @5 | 0.66 (L_links/fq) | 0.69 (L_links/fc) |
| Visual Genome | YAGO | @1 | 0.45 (S/fc) | 0.44 (L_links/fc) |
| Visual Genome | YAGO | @3 | 0.60 (S/fc) | 0.54 (S_links/fc) |
| Visual Genome | YAGO | @5 | 0.70 (S_links/fc+fd) | 0.57 (S_links/fc) |

## Descriptive changes from the printed values

Of 216 comparable-by-label cells: 61 higher, 154 lower, 1 unchanged to 0.01 percentage points.
The differences below use unrounded updated fractions versus the paper's two-decimal printed values, so changes close to zero can reflect original rounding alone.

| Direction | Dataset | Graph | Condition | Metric | Printed | Updated | Δ pp |
|---|---|---|---|---|---:|---:|---:|
| Largest decreases | MS COCO | YAGO | S_links/fc+fd | hit@1 | 0.71 | 0.10 | -61.00 |
| Largest decreases | MS COCO | Wikidata | L/fc | hit@1 | 0.69 | 0.10 | -59.00 |
| Largest decreases | MS COCO | Wikidata | L/fc | hit@5 | 0.80 | 0.21 | -58.75 |
| Largest decreases | MS COCO | Wikidata | L/fc | hit@3 | 0.75 | 0.18 | -57.50 |
| Largest decreases | MS COCO | Wikidata | L/fc+fd | hit@3 | 0.78 | 0.21 | -56.75 |
| Largest increases | Visual Genome | Wikidata | L_links/fc | hit@3 | 0.20 | 0.61 | +41.32 |
| Largest increases | Visual Genome | DBpedia | L_links/fc | hit@1 | 0.24 | 0.58 | +34.36 |
| Largest increases | Visual Genome | Wikidata | L_links/fc | hit@5 | 0.35 | 0.69 | +33.78 |
| Largest increases | MS COCO | Wikidata | L_links/fc | hit@1 | 0.14 | 0.48 | +33.50 |
| Largest increases | Visual Genome | Wikidata | L_links/fc | hit@1 | 0.05 | 0.37 | +31.93 |

## Publication audit and limits of comparison

- Original source: Adamik et al., *Advancing Robotic Perception with Perceived-Entity Linking* (ISWC 2024), [Table 1](https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf#page=14). All 216 printed cells were independently checked against the author PDF. Reference SHA-256: `0044159a38051ab667b13615e2191aa260284436a7da93ee98fd6498fcb59622`.
- The printed COCO Wikidata L/fq triplet is 0.50, 0.70, 0.65; DBpedia S_links/fc is 0.24, 0.19, 0.56. Both decrease with k and therefore cannot be prefixes of one ranking evaluated on the same denominator.
- The archived COCO query-only file has @1/@5/@10 flags even though the paper prints @1/@3/@5; the same positional values match nearly all printed query-only cells. Separate unordered queries for each LIMIT can also produce changing candidate sequences. The raw original query replies are unavailable. A shifted transfer of numbers from the preceding row is consistent with the DBpedia anomaly, but is not proven. The original paper's historical @3 values must not be reconstructed by relabelling @5.
- The archived final Visual Genome aggregates match the printed table to two decimals, but 27 L_links cells have only 59 or 60 observed rows, rather than all 2,399; the updated evaluation keeps all 2,399 entries in each denominator.
- New ground truth is pinned to the original author datasets (80 COCO entries, 2,399 Visual Genome entries). Missing ground-truth entities contribute zero with fixed denominator; query failures and pending rankings are separately counted, not silently counted as misses. Each Hit@k is derived from one ranking prefix, so every complete triplet must be monotone.
- The new baseline uses original candidate query families grouped into separately limited subqueries, numeric outgoing-link sorting for pooled candidate selection, deduplication, deterministic name selection before truncation, and max WordNet path similarity over noun senses. The approved parent rule chooses the minimum English instance-class label or, if absent, the minimum subclass label. The historical parent LIMIT 1 was unordered. Raw candidate order in query families without ORDER BY remains unspecified; saved raw responses and ranking prefixes make each recorded execution replayable.
- Wikidata is acquired from the official v2 QLever live endpoint, not the original 2024 service or a frozen local snapshot. YAGO uses verified 4.6 graph files excluding RDF-star metadata and rejected-fact logs. DBpedia uses the archived DICE December 2022 snapshot with audited percent-encoding of forbidden raw IRIREF characters. Releases and acquisition engines differ, so deltas cannot isolate the cause of the historical errors or demonstrate controlled algorithmic improvement.
- The updated tables are a defensible, fresh baseline. They are not an exact reproduction of all historical measurements or a silent correction of the published paper. Keep both versions and describe the method/data changes in any thesis or publication update.

## Exact updated run manifests

- **YAGO**: `20270101T191712Z-deterministic-yago-coco-vg-full`; http://127.0.0.1:7013/; instance_first_min_english_label; complete; snapshot YAGO 4.6; started 2027-01-01T19:17:12.950027+00:00.
- **Wikidata**: `20270101T191712Z-deterministic-wikidata-coco-vg-full`; https://query-next.wikidata.org/sparql; instance_first_min_english_label; complete; snapshot live; started 2027-01-01T19:17:12.903526+00:00.
- **DBpedia**: `20270101T200748Z-deterministic-dbpedia-coco-vg-full`; http://127.0.0.1:7012/; instance_first_min_english_label; complete; snapshot DBpedia 2022-12 (DICE archived Turtle) (IRI syntax repaired); started 2027-01-01T20:07:51.715051+00:00.
  - DBpedia repair audit: 163,646 IRI occurrences across 114,470 lines; 1,189,787,585 input and 1,189,787,585 output lines.
