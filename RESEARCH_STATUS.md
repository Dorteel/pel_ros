# Research status — 2026-12-22

## Latest finding: original source recovered

Authorized GitHub access recovered `Dorteel/pel` at `b57cba56` (2024-04-15),
including original COCO/VG truth and final VG measurements. All 108 published
VG metric cells recalculate exactly at two decimals. However, the 27 L_links
cells contain only 59/60 observed entries in the recovered artifact; 81 others
contain all 2,399. See `research/reproduction/author_source_audit.md`.

The original implementation differs materially from the paper-text reconstruction.
Exact cache replay verifies that reconstruction, not author-code equivalence.
Earlier source-unavailability statements below describe the initial recovery only.


## Recovered state

The working tree was clean. `research/paper-reproduction` ended at `374601a`
(two research commits over ROS commit `9f7d076`); `research/paper-improvements`
ended at its direct child `c5da74d`. Neither branch nor history is replaced.
The root README was empty and there were no repository AGENTS instructions.

The original paper is Adamik et al., *Advancing Robotic Perception with
Perceived-Entity Linking*, ISWC 2024, DOI 10.1007/978-3-031-77850-6_11.
The author-hosted PDF was read through web access on 2026-12-22:
https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf
Sections 4–5 and Algorithms 1–2 support the existing conceptual decomposition.
Exact query text, tie handling and similarity normalization remain inferred.
The publisher record dates the proceedings chapter to 2025; the conference
and author preprint are 2024. The PDF is linked rather than redistributed.

## Evidence available

- Six stored baseline runs: COCO 80 entries per graph; Visual Genome 600 for
  WikiData/YAGO and 150 for DBpedia; all 12 conditions, no recorded failures.
- Ground truth: reconstructed COCO plus 1,965 cross-graph VG entries; original
  publication used 2,399. Raw VG object-synset ZIP is tracked.
- About 211 MB of ignored SQLite responses exist locally. These are **not in
  a clean clone**. Offline mapping requires them; evaluation of stored ranks
  does not. Cached responses can have different acquisition times.
- Improvements branch: H1–H5, ten candidate recordings, two analysis reports,
  notebooks and manuscript. Its original 39 tests passed in 44.78 seconds.
- Python environment exists locally. Clean installation is a separate check;
  installed packages alone do not prove the pinned requirements are available.

## Verification gaps and priorities

The baseline is a partial scientific reproduction, not a match to published
numbers. Historical measurements are not newly collected results. No YOLO
recognition experiment, original graph snapshot or external EL baseline is
reproduced. See `research/reproduction/specification.md` for I1–I10/D1–D6.

The old improvement regression permits hit@1 disagreements and checks neither
full ranks nor exact production replay. Candidate recordings cap class labels
at 15 and descriptions at 300 characters. Their relationship to the baseline
must be audited before stronger improvement claims are made. The split uses
synset keys although prediction sees labels; overlapping labels and COCO
membership need explicit checks. YAGO test exposure was already disclosed.

Current work adds executable data-integrity checks, an explicit experimental
procedure, provenance and separate output directories before reassessing
improvements. Updated outcomes are recorded in EXPERIMENTS.md.

## Verified baseline increment

All 1,590 entries and all 12 conditions replay exactly against the recovered
SQLite cache after restructuring. Integrity auditing passes all six historical
files. The updated reproduction suite has 38 passing tests. Entry-point scripts,
central configuration, run metadata and persistent research documents now exist.
