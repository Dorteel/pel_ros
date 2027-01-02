#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
PYTHONDONTWRITEBYTECODE=1 "${PYTHON:-python3}" -m unittest discover -s algorithm/tests -v
PYTHONDONTWRITEBYTECODE=1 "${PYTHON:-python3}" -m unittest discover -s experiment/tests -v
PYTHONDONTWRITEBYTECODE=1 "${PYTHON:-python3}" -m unittest discover -s evaluation/tests -v
