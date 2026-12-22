#!/usr/bin/env bash
# Validate and tabulate stored measurements; no graph queries or WordNet lookup.
set -euo pipefail
cd "$(dirname "$0")"
PYTHON="${PYTHON:-.venv/bin/python}"
export NLTK_DATA="$PWD/research/data/nltk${NLTK_DATA:+:$NLTK_DATA}"
if [ "${1:-}" = "--author" ]; then
  exec "$PYTHON" research/experiments/evaluate_author_results.py
fi
RESULTS="${1:-research/experiments/results/reproduction}"
"$PYTHON" research/experiments/audit_results.py --results-dir "$RESULTS"
"$PYTHON" research/experiments/summarise_results.py --results-dir "$RESULTS"
