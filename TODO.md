# Prioritized remaining work

- P0: recover authors' original SPARQL and truth if their repository becomes
  accessible; avoid attributing every mismatch to graph drift.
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
