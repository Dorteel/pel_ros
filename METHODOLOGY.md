# Methodology and executable reading order

Source: [author preprint](https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf),
Algorithms 1–2 and Sections 3–5; inspected 2026-12-22. Detailed scientific
interpretations are retained in `research/reproduction/specification.md`.
P = published; I = inferred; D = technical adaptation; H = improvement.

| Level / paper | Concept and equation | Implementation | Verification / evidence | Status |
|---|---|---|---|---|
| Objective / §5 | Labels → target KG identifiers | `research/experiments/configurations/reproduction.json` | six runs under `research/experiments/results/reproduction/` | partial reproduction, D1–D4 |
| Procedure / §5.1 | sample → map → evaluate → record | `pel/experiment.py::reproduce_experiment`, `experiments/run_mapping_experiment.py` | `test_experiment.py`: end-to-end, failures, duplicate-label denominator | P + D2; no score changes |
| Selection / §5.1 | seeded, nested sample | `pel/sampling.py::select_entries` | nested sample and historical entry checks | D2, seed 0 |
| Observation / §3.2 | `G_o` triples with spatial/time grounding | `pel/observation_graph.py::from_detections` | `test_core.py::test_observation_graph_grounding` | adapter only; detector not executed |
| Candidate generation / §4.1 Alg. 1 | all WordNet lemma names, sorted by similarity | `pel/candidate_selection.py::select_candidate_names`, `collect_candidates` | candidate and pooling tests in `test_core.py` | P + I1, I9 |
| Name similarity / §4.1 | `1 - lev(a,b)/max(len(a),len(b))` | `pel/text_similarity.py` | distance identities, bounds | normalization I2 |
| Disambiguation / §4.2 Alg. 2 | maximum class/label path similarity | `pel/disambiguation.py::class_similarity`, `disambiguate` | class and ranking tests | P + stable ties I7 |
| WordNet operations / §4 | `1/(1+d)` | `pel/wordnet_access.py` | path-distance tests | I7/I10, NLTK default synthetic-root behavior retained |
| Graph access / §5.1 | S, S_links, L, L_links | `pel/knowledge_graphs.py`, `pel/mapping.py` | query shapes and fake-graph tests | I3–I6; original SPARQL unavailable |
| Evaluation / §5.2 | `hit@k = hits / all entries` | `pel/evaluation.py`, `experiments/summarise_results.py` | metric tests; `pel/result_integrity.py` | I8; empty truth is a miss |
| Reporting / Table 1 | 72 conditions × 3 metrics | `experiments/audit_results.py`, `make_reproduction_figures.py` | per-record consistency and exact replay comparison | tracked historical results remain immutable by default |
| Infrastructure | cached HTTP, run provenance | `pel/sparql_client.py`, `pel/provenance.py` | offline replay; input digests, revision, versions | cached timeouts are historical failures, not proof of absent entities |

Paths beginning `pel/`, `experiments/` or `test_` are relative to `research/`
(`test_` files are in `research/tests/`). The higher-level procedure is the
recommended starting point; descend into each named scientific component.
ROS packages retain their domain-specific layout and are excluded from this
label-level experiment by `research/COLCON_IGNORE`.

## Fidelity boundaries

The published method is under-specified. Existing I1–I10 are assumptions,
not recovered author code. Physical-sense restriction, directed taxonomy scores,
gloss evidence and fusion are improvements and belong only on the improvements
branch. No benchmark optimization belongs in the reproduction branch.

A passed artifact audit proves internal consistency, not ground-truth validity.
Exact replay against cached responses tests implementation preservation; it does
not recover a missing historical graph snapshot. Wilson intervals describe this
sample, not changes caused by graph drift or curation. The published table's two
non-monotone hit@k rows are preserved rather than silently corrected.

## Author artifact track (recovered after baseline verification)

Original §5.1 truth → `data/author_ground_truth/*.json`; Table 1 VG flags →
`experiments/results/author/visual_genome_hits.csv.gz`; aggregation →
`experiments/evaluate_author_results.py::evaluate`; tests →
`tests/test_author_artifacts.py`; evidence → `results/author/table_audit.json`.
These preserve author measurements, not new predictions. Missing flags remain
missing and denominators are explicit. Source differences are enumerated in
`reproduction/author_source_audit.md`, superseding unavailable-source assumptions.
