# Prioritized remaining work

- P0 done: original source, original 80/2,399-entry truth and final VG results
  recovered from private Dorteel/pel via authorized connector. Source audit is
  in research/reproduction/author_source_audit.md.
- P1/P3: implement a separately named source-compatible execution profile,
  preserving WordNet31 noun lookup, top-5 hash-dependent expansion, query limits,
  UNION casing, duplicate rows, first-sense scoring and source sort semantics.
  Record Python hash seed and tie behavior; do not silently replace old results.
- P4: trace the missing 2,339/2,340 L_links observations in the final author CSV;
  recover the COCO result file and identify the exact run producing each table.
- P1 done: strict cache replay and isolated dependency/test checks pass. Preserve
  this exact regression gate rather than loosening acceptance tolerances.
- P2: maintain the narrative experiment, component contracts and traceability.
  Existing concept modules and ROS package boundaries should remain stable.
- P3/P4: acquire reproducible graph snapshots or package distributable query
  recordings with provenance; evaluate all reconstructed VG entries. Clean
  clones currently contain stored results but not SQLite response caches.
- P4: reproduce external Spotlight/AIDA baselines when available, and separately
  evaluate recognition if claiming a complete sensor-to-KG pipeline.
- P5 (improvements branch): audit per-label replay and development/test overlap;
  use grouping by observable label for future tuning. Preserve prior reports.
- P5: prioritize retrieval recall and fixed-candidate scoring sensitivity, with
  explicit hypotheses, ablations and negative results. Held-out data already
  inspected is exploratory, not a fresh confirmatory test.
- P6: retain execution metadata, clean-install instructions and exact commands;
  keep these documents consistent with measured outcomes.
