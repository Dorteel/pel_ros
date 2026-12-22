#!/usr/bin/env bash
# Repository-level test entry point.
#   ./test.sh            offline unit tests of the research code
#   ./test.sh --all      additionally re-derive the tables from stored results
# The ROS 2 packages keep their own ament tests (colcon test); research/ is
# excluded from colcon by research/COLCON_IGNORE.
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-}" in
  ""|--all) ;;
  *) echo "Usage: ./test.sh [--all]" >&2; exit 2 ;;
esac
PYTHON="${PYTHON:-.venv/bin/python}"
[ -x "$PYTHON" ] || PYTHON=python3
export NLTK_DATA="$PWD/research/data/nltk${NLTK_DATA:+:$NLTK_DATA}"
PYTHONPATH=research "$PYTHON" -m pytest research/tests -q
if [ "${1:-}" = "--all" ]; then
  "$PYTHON" research/experiments/evaluate_author_results.py
  "$PYTHON" research/experiments/audit_results.py
  "$PYTHON" research/experiments/summarise_results.py > /dev/null
  echo "summary tables regenerated from stored results"
fi
