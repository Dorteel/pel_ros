#!/usr/bin/env bash
# Isolated research environment; does not install or modify ROS packages.
set -euo pipefail
cd "$(dirname "$0")"
VENV_PATH="${PEL_VENV:-.venv}"
python3 -m venv "$VENV_PATH"
env -u PYTHONPATH "$VENV_PATH/bin/python" -m pip install -r research/requirements.txt
mkdir -p research/data/nltk
chmod 700 research/data/nltk
env -u PYTHONPATH "$VENV_PATH/bin/python" - <<'PY'
import nltk
for corpus in ('wordnet', 'wordnet31', 'omw-1.4'):
    if not nltk.download(corpus, download_dir='research/data/nltk', raise_on_error=True):
        raise SystemExit(f'failed to download {corpus}')
PY
printf '%s\n' 'Installed. Run ./test.sh (set PYTHON if PEL_VENV was customized).'
