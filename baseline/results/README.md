# Revised PEL evaluation, 1–2 January 2027

These are the **completed revised baseline** results, not a reconstruction of the
original 2024 graph state or a formal correction to the published paper. The
frozen original ground truth remains unchanged. All twelve experimental
conditions were evaluated for both datasets on all three graphs.

| Graph | COCO | Visual Genome | Recorded successful query responses | Source |
| --- | ---: | ---: | ---: | --- |
| [Wikidata](20270101T191712Z-deterministic-wikidata-coco-vg-full/) | 960 | 28,788 | 24,729 | Official live SPARQL v2, 1–2 January 2027 |
| [YAGO](20270101T191712Z-deterministic-yago-coco-vg-full/) | 960 | 28,788 | 22,566 | YAGO 4.6, local QLever |
| [DBpedia](20270101T200748Z-deterministic-dbpedia-coco-vg-full/) | 960 | 28,788 | 22,238 | DICE December 2022 DBpedia archive, IRI syntax repaired, local QLever |

**89,244/89,244 ranked results, no failed or pending rankings.** An empty
candidate list is a valid result; missing ground truth is scored as zero with the
fixed dataset denominator. [Summary and limitations](20270102-paper-comparison/summary.md),
[complete updated tables](20270102-paper-comparison/updated_tables.md),
[comparison against all 216 published values](20270102-paper-comparison/paper_comparison.md),
[LaTeX table](20270102-paper-comparison/updated_tables.tex),
[exact numerical comparison CSV](20270102-paper-comparison/comparison.csv).

**Verified offline replay:** all 89,244 ranked candidate lists reconstructed exactly from the public recordings; all 216 evaluated metric values and 51 unit tests also passed. See [replay verification](20270102-paper-comparison/replay_verification.json).

## Run artifacts

Each graph folder contains the evaluated `coco.csv` and `visual_genome.csv`,
public manifest, archive metadata, and `run-recordings.tar.gz`. The compressed
archive contains the **complete ranked outputs**, frozen inputs, progress and
manifest, every successful query's exact text, endpoint, original retrieval
time, byte-exact response body and body digest, plus request timing/status. It
contains a snapshot manifest for each local graph. Private HTTP transport
headers (e.g. cookies, client identifiers) are removed in the public copies;
only response-validity headers are retained. The two unsuccessful intermediate
Wikidata attempts are represented by status/timing, not raw error bodies. Original
unredacted records remain local. The graph source/engine configuration is
unchanged; in the public DBpedia manifest, the repair audit/source references
are portable paths instead of machine-specific paths.

The full DBpedia IRI repair [source and audit](20270102-paper-comparison/provenance/)
are included separately. The audit digest in the graph manifest refers to the
*uncompressed* TSV. The archive retains all query response bodies; these are
not knowledge graph dumps. The YAGO and DBpedia local indexes themselves are
not included. The optional Wikidata dump is not required for this experiment.

## Verify and evaluate a saved run

From `baseline/`, verify published artifact integrity and unpack into a fresh
scratch directory (do not overwrite existing live runs):

```bash
sha256sum -c results/SHA256SUMS
mkdir -p runs/published-20270102
for dir in results/*-deterministic-*-full; do
  tar -xzf "$dir/run-recordings.tar.gz" -C runs/published-20270102
done
run=runs/published-20270102/20270101T191712Z-deterministic-wikidata-coco-vg-full
python -m evaluation.evaluate --run-dir "$run" --dataset coco
python -m evaluation.evaluate --run-dir "$run" --dataset visual_genome
```

Evaluation reads only the stored rankings. For *algorithmic replay*, with
WordNet 3.1 and Python dependencies installed, use the same exact recorded
query configuration to reconstruct predictions without touching a KG:

```bash
python -m experiment.experiment --mode replay --query-style historical \
  --graph wikidata --wikidata-endpoint https://query-next.wikidata.org/sparql \
  --deterministic-parents --dataset coco visual_genome \
  --recordings "$run/queries" --run-dir runs/replay-wikidata-20270102
```

For DBpedia or YAGO instead, set `run` to the corresponding extracted run and
use `--local-snapshot "$run/snapshot.json"` in place of `--graph wikidata
--wikidata-endpoint ...`. The loopback endpoint in the snapshot identifies its
recordings; no live local server is required in replay mode. Missing or failed
recordings cause replay to stop instead of falling back to the network. The
recorded graph sources and WordNet settings are stated in each manifest.

## Source attribution

- Ground-truth benchmark and historical table: Adamik et al., *Advancing Robotic
  Perception with Perceived-Entity Linking*, ISWC 2024, [Table 1](https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf#page=14),
  DOI [10.1007/978-3-031-77850-6_11](https://doi.org/10.1007/978-3-031-77850-6_11).
- Wikidata structured data and contributors, [CC0](https://www.wikidata.org/wiki/Wikidata:Data_access).
- [YAGO 4.6](https://yago-knowledge.org/downloads/yago-4-6), YAGO team at Télécom
  Paris, Creative Commons Attribution, based on Wikidata and schema.org.
- DBpedia contributors and the [DICE December 2022 snapshot](https://files.dice-research.org/datasets/WHALE/IEEE_Big_Data/dbpedia/dbpedia-snapshot-2022-12.ttl.zst).
  DBpedia-derived data is made available under its [CC BY-SA 3.0 / GFDL terms](https://mappings.dbpedia.org/index.php/DBpedia_Mappings:Copyrights);
  source IRIs are preserved in results. The syntax repairs and their provenance
  are disclosed. This attribution concerns the source data, not a change to
  the code's license.

Older pilot/preview files and unfinished runs are retained locally and are not
mixed with the final results. The original paper's historical measurements
remain separate; differences may reflect both method and graph/engine changes.
