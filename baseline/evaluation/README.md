# Evaluation policy

- Compute hit@k from prefixes of the same saved ranking, using the same dataset membership at every k.
- An entry with no ground-truth entity for the target graph contributes zero to every hit@k, and remains in the denominator (e.g. all 80 COCO entries for each graph, including the 15 missing YAGO mappings).
- A transport failure is distinct from a genuinely empty ranking. An incomplete acquisition is reported as incomplete; it must not be silently counted as a miss.

This policy documents the intended clean baseline; it does not assert that every historical script implemented it consistently.
