#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
PYTHON="${PYTHON:-.venv/bin/python}"
export NLTK_DATA="$PWD/research/data/nltk${NLTK_DATA:+:$NLTK_DATA}"
exec "$PYTHON" research/experiments/run_reproduction.py "$@"
