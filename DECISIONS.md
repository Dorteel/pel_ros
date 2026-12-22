# Decisions

## 2026-12-22 — preserve the research lineage

Work starts from existing reproduction branch `374601a`; improvements remain
on their existing branch. Integrate baseline engineering into improvements by
merge, without rewriting either history. Preserve ROS packages, old measurements,
figures and narrative as historical evidence.

## Scientific architecture

The original modules already follow the paper's concepts. Reorganizing every
file would break links without making the science clearer. Extract the missing
high-level experiment into `pel/experiment.py`, sampling into `pel/sampling.py`,
validation into `pel/result_integrity.py`, and infrastructure metadata into
`pel/provenance.py`. Keep CLI wrappers thin and algorithm equations unchanged.
The reusable `load_entries` entry point remains available to older analyses.

## Failure and provenance semantics

A query error is missing evidence, not scientifically established NIL. Preserve
its diagnostic result, mark the run incomplete and exit 2. Evaluation rejects
incomplete runs. Record source revision, package versions, machine architecture,
CPU count, input digests and execution mode. Do not collect credentials, hostnames
or environment contents. Host timestamps are explicitly labelled; the session
report uses the user-facing date 2026-12-22. Replay time is not graph acquisition
time. Original results lack that metadata; do not retrospectively invent it.

## Repeatability and output locations

Default new runs to ignored `research/runs/`. Cache replay is the default for
`reproduce.sh`; `--live` explicitly enables network measurements. Full means all
currently reconstructed entries, not the paper's unavailable 2,399 entries.
Expose smoke, recorded-sample and full profiles. Keep per-label predictions
shared across senses but evaluate each ground-truth entry separately.

## Baseline semantics retained pending sensitivity research

Do not change pooling, casing, URI normalization, NLTK synthetic-root path
behavior, stable ties or cached-timeout policy merely to improve agreement.
Document them and investigate alternatives on the improvements branch. A query
with a cached error still causes failure until deliberately reacquired; reruns
alone do not clear cached errors.

## Author source discovered after reconstruction verification

Use authorized connected GitHub access where public browsing fails. Preserve
a separate author-artifact track; do not rewrite historical reconstruction or
pretend its cached exactness establishes source equivalence. Record all 108 VG
aggregates with observed denominators. Missing source flags must never become
false or disappear without coverage disclosure. Original source semantics and
bugs require a separate profile; no original Python hash seed is known.
