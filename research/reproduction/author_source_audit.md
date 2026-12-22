# Recovered author source and measurements — 2026-12-22

## Source identity and scope

The connected GitHub account can read private repository
[Dorteel/pel](https://github.com/Dorteel/pel), commit
`b57cba56cec75a7f2416ee9e4a91fa3170c38821` (2024-04-15). Public browsing alone
could not read it. This supersedes the earlier "original code unavailable"
assumption; it does not change the provenance of the November reconstruction.
The author's README states MIT licensing. No repository was published or changed
remotely. Raw source remains an ignored local research copy.

Recovered files include `pel.py`, `utils/query.py`, `experiment_vg.py`,
`experiment_vg copy.py`, `experiment_yolo.py`, `analyze.py`, both ground-truth
CSVs and `data/results/vg_final_results.csv`. Some scripts reference older APIs
or absent filenames, so this is not assumed to be a ready-to-run frozen release.

## What now reproduces directly

`research/data/author_ground_truth/` preserves **80 original COCO entries** and
**2,399 original VG entries**. These are separate from the reconstructed truth;
no historical run has been relabelled.

The compact `research/experiments/results/author/visual_genome_hits.csv.gz`
preserves all 108 per-entry metric columns from the final author CSV, including
missing values. `evaluate_author_results.py` recalculates the proportions and
matches **108/108 published Visual Genome metric cells at two decimals**.
This reproduces aggregation of author measurements, not independently acquired
predictions. Input digests and conversion provenance accompany the archive.

**Coverage caveat:** 81 cells contain 2,399 observed flags. The 27 `L_links`
cells contain only **59 or 60** flags: WikiData fq/fc have 60; all other L_links
conditions have 59. Their other entries are blank, not false. Means over the
available flags recover the published values. The artifact does not establish
why those values are missing, or prove that the publication used only those
observations. Treating these cells as a complete 2,399-entry evaluation is
unsupported by the recovered file. No observed row violates hit@1 ≤ hit@3 ≤ hit@5.

## Source-code discrepancies from the reconstruction

| Component | Pinned author source | Earlier reconstruction |
|---|---|---|
| WordNet | `pel.py`: WordNet **3.1**, nouns | WordNet 3.0, all POS |
| Lookup | original, underscored, spaceless, then final token | underscored phrase only |
| Expansion | includes original string and underscore/space lemma variants | all expanded space-form lemmas; inflected raw label may disappear |
| Name selection | iterate a Python set; take first `cand_n=5` **before** sorting raw edit distance | all names, normalized edit similarity, stable order |
| Retrieval limit | `experiment_vg.py`: 5 per name | 50 per name |
| Casing | UNION of raw label and `capitalize()` in every graph | one graph-dependent casing |
| Pool | concatenate rows, no entity deduplication | deduplicate by entity |
| Link ordering | experiment sorts `linkout` ascending; `runQuery` leaves values as strings | numeric descending |
| Class access | class query LIMIT 1; OPTIONAL blocks; English labels | union of predicates, batched complete class labels, IRI fallback |
| Semantic score | first label noun sense against each class noun sense | maximum across all label/class senses |
| Tie behavior | pandas sort default, unspecified stability | explicit stable order |
| NIL | source handles absent result-column cases specially against string `None` | no retrieval or no truth always misses |

These are observed differences, not improvements to apply silently. In particular,
noun restriction (H2) is not novel relative to this author source, although it
remains a change relative to the reconstructed baseline. The ascending string
sort offers a concrete possible explanation for low published link-ordered
hit@1, but attribution requires source-specific query evidence.

The source set truncation is hash-seed dependent. The recorded probe executes
only the inspected `select_candidates` function in fresh processes under seeds
0, 1 and 2. See `results/author/hash_seed_probe.json` (under `experiments/`).
The original Python hash seed was not recovered. Source-faithful re-execution
must record it and preserve the source bugs separately from proposed corrections.

## Reproduction commands

```bash
python3 research/experiments/evaluate_author_results.py
./test.sh
# With an authorized checkout/export of the pinned original repository:
python3 research/experiments/import_author_artifacts.py --source-dir /path/to/author/source
```

A clean clone can recalculate the published VG table from the compact artifact.
It cannot independently requery the 2024 graphs. Full source-compatible replay,
original COCO result recovery and source-variant attribution remain open. The
old baseline is retained as a **paper-text reconstruction**, not claimed to be
equivalent to the newly recovered implementation.

## Controlled truth sensitivity

`python3 research/experiments/compare_ground_truth.py` holds reconstructed
predictions fixed and evaluates their top-k lists against both truths. COCO
uses exact labels (79 of 80 match); VG uses exact (label, synset) pairs (439
of 600 for WikiData/YAGO; 107 of 150 for DBpedia). No unmatched entry is
coerced into agreement. Changed truth sets: COCO 7/10/22 for WikiData/DBpedia/
YAGO; VG 45/21/77. Full metrics and matching rules are in
`experiments/results/author/truth_sensitivity.json`. This isolates truth changes
on the paired subset; it does not isolate graph drift or source-code changes.

The observed seed probe confirms that `orange` itself disappears from the
author's first five candidates under seeds 0 and 1, but is present under seed 2.
Re-run with `research/experiments/probe_author_determinism.py --source-file
/path/to/pel.py`; this needs WordNet 3.1 and the authorized source snapshot.

## Partial COCO artifact

`descriptors/results.csv` contains 80 original query-only observations at
hit@1/5/10. Of its 24 cells comparable to Table 1 (fq, hit@1/5), **17 match**
after rounding. It lacks fc/fd and hit@3, so it cannot reproduce the full COCO
table. The older evidence is preserved as `coco_query_only_legacy.csv.gz`; run
`python3 research/experiments/evaluate_author_coco.py` to inspect all differences.
