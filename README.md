# Perceived-Entity Linking research

**January 2027 revised evaluation:** [clean baseline and complete results](baseline/README.md) ([tables and recorded runs](baseline/results/README.md)). All 89,244 planned rankings are present. This fresh evaluation is separate from the historical reproduction described below.

Reproduction of Adamik et al., *Advancing Robotic Perception with Perceived-Entity
Linking* ([paper](https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf),
ISWC 2024). English detector labels are expanded through WordNet, retrieved from
WikiData/DBpedia/YAGO and ranked by class similarity. The research code is plain
Python, separate from the ROS 2 packages in this repository.

**Status: partial scientific reproduction, with original author artifacts recovered.**
[Author-source audit](research/reproduction/author_source_audit.md) documents exact
recovery of all 108 published VG metric aggregates and incomplete L_links coverage
(59/60 observed entries). Run `./evaluate.sh --author`.
The earlier baseline remains a paper-text reconstruction and differs from the
recovered author implementation.

 Both existing research branches are
preserved: `research/paper-reproduction` contains the baseline;
`research/paper-improvements` adds H1–H5, analysis and tutorials. Graph versions,
reconstructed truth and evaluation samples differ from the paper. Historical
results are evidence from the previous session, not newly acquired measurements.

## Install and verify

Python 3.12 with venv support and a C/C++ build toolchain is the intended
environment (the pinned Matplotlib builds from source on Python 3.12). Installation downloads
pinned Python dependencies and WordNet corpora into project-local directories:

```bash
./install.sh
./test.sh
./evaluate.sh
```

`./evaluate.sh` audits all six stored result files before regenerating the table.
It needs no endpoint access or private SQLite caches. `./test.sh --all` also
checks stored evidence and regenerates tables (the improvements branch adds its
tutorial checks). Set `PYTHON=/path/to/python` for a custom environment.

## Re-run the mapping experiment

```bash
./reproduce.sh --profile smoke       # five entries per dataset/graph, cached
./reproduce.sh --profile recorded    # 80 COCO, 600/150 VG, cached
./evaluate.sh research/runs/recorded
.venv/bin/python research/experiments/make_reproduction_figures.py \
  --results-dir research/runs/recorded --figures-dir research/runs/recorded/figures
.venv/bin/python research/experiments/audit_results.py \
  --results-dir research/runs/recorded \
  --reference-dir research/experiments/results/reproduction
./reproduce.sh --profile full --live # all reconstructed entries; network, potentially hours
```

Cached runs require `research/data/cache/*.sqlite`, which are ignored and **not
included in a clean clone**. A missing cache yields incomplete diagnostics and
a nonzero exit; it cannot establish a true NIL result. For a clean clone use
`--live` to collect graph responses. Live graph changes can alter results.
New runs are written to `research/runs/<profile>/`; historical measurements are
preserved. The centralized matrix is
`research/experiments/configurations/reproduction.json`.

The tracked datasets already support the label-level experiments. Data acquisition
and truth construction are explained in `research/reproduction/methodology.md`
and implemented in `research/experiments/build_ground_truth.py`; rebuilding truth
queries live graphs and changes the evaluation population. No image download is
needed for this benchmark. WordNet 3.0 drives scoring, 3.1 IDs drive truth mapping.

## Read the implementation as a scientific procedure

Start with `research/pel/experiment.py::reproduce_experiment`: select entries,
map labels, evaluate each sense, report failures. Descend into `mapping.py`,
`candidate_selection.py`, `disambiguation.py`, then mathematical operations and
graph infrastructure. This preserves the paper's conceptual terminology.

- [Research status](RESEARCH_STATUS.md): recovered context and limitations.
- [Methodology](METHODOLOGY.md): paper → functions → tests → evidence.
- [Experiment log](EXPERIMENTS.md), [decisions](DECISIONS.md), [remaining work](TODO.md).
- [Scientific specification](research/reproduction/specification.md) and
  [historical reproduction results](research/reproduction/results.md).

ROS packages retain their original structure; `research/COLCON_IGNORE` excludes
this experiment from colcon. Research verification does not exercise robot
hardware, YOLO inference or ROS integration.
