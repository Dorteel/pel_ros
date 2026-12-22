# Experiment log

## Historical evidence (November 2026; recovered, not newly measured)

Baseline commit `374601a`: 80 COCO entries for each graph; Visual Genome 600
WikiData, 150 DBpedia, 600 YAGO entries. Twelve conditions each. Source files:
`research/experiments/results/reproduction/{dataset}_{graph}.json`.
All six have empty `failed_queries`. Their 72 condition rows form Table 1;
original graph data and COCO truth differ from the publication.

Improvement commit `c5da74d` (on improvements branch): H1–H5, L_links for three
graphs and S_links for WikiData/YAGO, with development tuning, ablations and
paired comparisons. Prior test exposure on YAGO is disclosed in its hypotheses.

## E1 — recovery tests, 2026-12-22

Command: `./test.sh` on original improvements branch. Result: 39 passed,
44.78 seconds. This suite permits small hit@1 discrepancies in candidate replay;
passing it is not proof of exact agreement.

## E2 — baseline evidence and orchestration

Command: `.venv/bin/python research/experiments/audit_results.py`, then
`./test.sh` on the refactored reproduction branch. All 1,590 entries across six
runs pass integrity checks; all 38 tests passed (4.02 seconds). Checks include
sample identity, truth identity, ranking bounds, top-ten consistency, duplicate
records and unchanged candidate counts after disambiguation. Synthetic tests
exercise separate senses with one label and incomplete query evidence.

## E3 — exact baseline replay

Command: `./reproduce.sh --profile recorded`. Reads the recovered local SQLite
responses without network access; outputs to `research/runs/recorded/`.
Outcome: all six runs completed without failed queries. Strict comparison with
historical records passed exactly for all 1,590 entries, 19,080 condition-level
rank/count/top-ten records. No tolerance is used. Commands:

```bash
.venv/bin/python research/experiments/audit_results.py \
  --results-dir research/runs/recorded \
  --reference-dir research/experiments/results/reproduction \
  --output research/runs/exact-replay-audit.json
./evaluate.sh research/runs/recorded
.venv/bin/python research/experiments/make_reproduction_figures.py \
  --results-dir research/runs/recorded --figures-dir research/runs/recorded/figures
```

This confirms algorithm preservation against local cache bytes. It does not
establish agreement with the original published results or new live graphs.

## Environment check

The recovered `.venv` inherits system packages. `pip check` reports unrelated
missing `cffi` (PyNaCl) and `blosc2` (tables). An isolated temporary environment
is being checked separately; research tests passing does not certify every
system package. Shell DNS initially failed for the paper; web access succeeded.

## E4 — independent environment and failure handling

The isolated `/tmp/pel-clean-venv` installed every pinned requirement. With ROS
`PYTHONPATH` excluded, `pip check` reports no broken requirements.
`PYTHON=/tmp/pel-clean-venv/bin/python ./test.sh --all`: 38 tests passed in
4.46 seconds and all stored artifacts passed audit. Matplotlib 3.6.3 builds from
source on Python 3.12; allow build time and a compiler in a clean installation.
The installer explicitly excludes inherited ROS PYTHONPATH during installation.

Failure-path command using an empty temporary cache, one COCO/WikiData entry:
`run_mapping_experiment.py --dataset coco --kg wikidata --offline --max-entries 1
--cache-dir /tmp/pel-missing-cache --output-dir research/runs/missing-cache`.
Result: 28 missing queries, diagnostic file marked incomplete, exit status 2.
No failed query is certified as a successful reproduction. Four reproduction
figures were generated as both PNG and SVG in `research/runs/recorded/figures/`.

## E5 — recovered author measurements

Pinned private source: Dorteel/pel@b57cba56 (2024-04-15), retrieved through the
authorized GitHub connector. `import_author_artifacts.py` converted original
80 COCO/2,399 VG truth and compacted the final per-entry VG hit flags.
`python3 research/experiments/evaluate_author_results.py`: all 108 published
VG cells match at two decimals. Coverage: 81 cells n=2,399, 6 cells n=60,
21 cells n=59. No observed-row monotonicity violation. This is aggregation
reproduction, not new KG acquisition. Full source-code re-execution is pending.

The corrected install.sh also completed all three project-local corpus downloads
in the isolated environment. Its corpus directory is private (mode 700), as
required by NLTK. The earlier failed installer attempt is resolved.

Author baseline checks: 40 tests passed in 5.38 seconds. The source selection
probe on Python 3.12/WordNet 3.1 confirms seed-dependent candidate membership
(seeds 0, 1, 2). A paired truth-sensitivity experiment retains fixed predictions
and stores all hit@1/3/5 changes; coverage and changed-truth counts are documented
in author_source_audit.md. Original benchmark recovery is not a new live run.
