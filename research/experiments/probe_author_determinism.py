"""Probe inspected author candidate selection under explicit Python hash seeds.

Requires the authorized pinned source file; does not import/run its graph code.
Use --source-file /path/to/author/pel.py. Source execution is limited to the
select_candidates function, which is identified by its recorded source digest.
"""
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

RESEARCH = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-file', type=Path, required=True)
    parser.add_argument('--worker', action='store_true')
    parser.add_argument('--output', type=Path, default=RESEARCH / 'runs/author_hash_probe.json')
    args = parser.parse_args()
    if args.worker:
        import nltk
        from nltk.corpus import wordnet31 as wn
        tree = ast.parse(args.source_file.read_text())
        function = next(node for node in tree.body
                        if isinstance(node, ast.FunctionDef) and node.name == 'select_candidates')
        namespace = {'wn': wn, 'nltk': nltk}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(args.source_file), 'exec'), namespace)
        print(json.dumps({label: namespace['select_candidates'](label, 5)
                          for label in ('orange', 'couch', 'sports ball')}))
        return
    observations = {}
    for seed in (0, 1, 2):
        result = subprocess.run([sys.executable, __file__, '--source-file', str(args.source_file), '--worker'],
                                env={**os.environ, 'PYTHONHASHSEED': str(seed)},
                                capture_output=True, text=True, check=True)
        observations[str(seed)] = json.loads(result.stdout)
    report = {'source_sha256': hashlib.sha256(args.source_file.read_bytes()).hexdigest(),
              'source_commit': 'b57cba56cec75a7f2416ee9e4a91fa3170c38821',
              'function': 'pel.py::select_candidates', 'candidate_limit': 5,
              'observed': observations}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print('Wrote', args.output)


if __name__ == '__main__':
    main()
