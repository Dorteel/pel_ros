# Evaluation policy

- Compute hit@k from prefixes of the same saved ranking, using the same dataset membership at every k.
- An entry with no ground-truth entity for the target graph contributes zero to every hit@k, and remains in the denominator (e.g. all 80 COCO entries for each graph, including the 15 missing YAGO mappings).
- A transport failure is distinct from a genuinely empty ranking. An incomplete acquisition is reported as incomplete; it must not be silently counted as a miss.

This policy documents the intended clean baseline; it does not assert that every historical script implemented it consistently.

## Run evaluation

From the baseline directory, use the frozen dataset snapshot and saved ranking
records. The evaluator does not query any knowledge graph.

```bash
python -m evaluation.evaluate --run-dir runs/YOUR-RUN --dataset coco --output results/YOUR-RUN/coco.csv
```

A completed COCO group can be evaluated while Visual Genome is still running.
Each condition includes its fixed denominator, missing ground truth, valid,
failed and pending acquisitions, observed hit counts, and coverage. Hit@1,
Hit@3 and Hit@5 are left blank for incomplete conditions, rather than counting
network errors as misses. The endpoint, parent selection policy, snapshot
version, dataset hash and run ID remain in the result.
