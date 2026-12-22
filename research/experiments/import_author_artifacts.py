"""Import a pinned author snapshot into small, inspectable research artifacts.

This is data conversion, not a new experiment. Full private source stays in an
ignored local directory; only benchmark truth and recorded hit flags are kept.
Requires author repository commit b57cba56cec75a7f2416ee9e4a91fa3170c38821.
"""
import argparse
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[1]
AUTHOR_COMMIT = 'b57cba56cec75a7f2416ee9e4a91fa3170c38821'


def read_csv(path):
    with path.open(newline='') as handle:
        return list(csv.DictReader(handle))


def truth_entries(rows, dataset):
    synset_field = 'wn_synset' if dataset == 'coco' else 'VG synset'
    return [{'label': row['name'], 'synset': row[synset_field],
             'ground_truth': {kg: [row[kg]] if row[kg] not in ('', 'None', 'nan') else []
                              for kg in ('wikidata', 'dbpedia', 'yago')}} for row in rows]


def compact_hits(rows):
    """Keep every measured hit flag, preserving missing evidence and rejecting unrecognized tokens."""
    columns = [name for name in rows[0] if name.endswith(('hit@1', 'hit@3', 'hit@5'))]
    if len(columns) != 108:
        raise ValueError(f'expected 108 metric columns, found {len(columns)}')
    output = io.StringIO(newline='')
    writer = csv.DictWriter(output, fieldnames=['name', 'VG synset', *columns], lineterminator='\n')
    writer.writeheader()
    for row in rows:
        if any(row[c].lower() not in ('true', 'false', '') for c in columns):
            raise ValueError('unrecognized author measurement')
        writer.writerow({**{c: row[c].lower() for c in columns},
                         'name': row['name'], 'VG synset': row['VG synset']})
    return output.getvalue().encode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path, required=True)
    args = parser.parse_args()
    sources = {'coco': args.source_dir / 'data/mscoco-groundtruth.csv',
               'visual_genome': args.source_dir / 'data/vg_wd_yago_dbpedia_name.csv',
               'results': args.source_dir / 'data/results/vg_final_results.csv'}
    output = RESEARCH / 'data/author_ground_truth'
    output.mkdir(parents=True, exist_ok=True)
    for dataset in ('coco', 'visual_genome'):
        entries = truth_entries(read_csv(sources[dataset]), dataset)
        (output / f'{dataset}.json').write_text(json.dumps({
            'source_commit': AUTHOR_COMMIT, 'source_path': str(sources[dataset].relative_to(args.source_dir)),
            'entries': entries}, indent=1) + '\n')
    results = RESEARCH / 'experiments/results/author'
    results.mkdir(parents=True, exist_ok=True)
    payload = compact_hits(read_csv(sources['results']))
    (results / 'visual_genome_hits.csv.gz').write_bytes(gzip.compress(payload, mtime=0))
    legacy_coco = args.source_dir / 'descriptors/results.csv'
    if legacy_coco.exists():
        sources['legacy_coco'] = legacy_coco
        (results / 'coco_query_only_legacy.csv.gz').write_bytes(gzip.compress(legacy_coco.read_bytes(), mtime=0))
    manifest = {'repository': 'https://github.com/Dorteel/pel', 'commit': AUTHOR_COMMIT,
                'access': 'authorized private GitHub connector, 2026-12-22',
                'kind': 'author measurements, not newly measured predictions',
                'sources_sha256': {str(p.relative_to(args.source_dir)): hashlib.sha256(p.read_bytes()).hexdigest()
                                   for p in sources.values()},
                'conversion': 'CSV truth to JSON sets; lowercase hit flags; unused blank columns omitted'}
    (results / 'provenance.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print('Imported author truth and recorded hit flags; no endpoint requests.')


if __name__ == '__main__':
    main()
