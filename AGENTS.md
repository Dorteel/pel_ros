# Repository research instructions

Read README.md, RESEARCH_STATUS.md, METHODOLOGY.md, DECISIONS.md, EXPERIMENTS.md
and TODO.md before research work. Detailed paper assumptions are in
research/reproduction/specification.md. Preserve existing work and history.

- Use research/paper-reproduction for faithful baseline work and
  research/paper-improvements for scientific changes. Do not insert improved
  scores into the baseline. Merge engineering fixes forward without rebasing.
- Begin with tests. `./test.sh` runs offline research tests; ROS has separate
  ament/colcon tests. Do not claim ROS was validated by the research suite.
- Preserve historical results. New runs go in ignored research/runs/ by default.
  Exact cached replay is distinct from new live acquisition and from evaluation
  of stored ranks. Never call incomplete runs successful reproductions.
- Use the top-level procedure in research/pel/experiment.py to explain execution.
  Prefer domain functions, explicit data and documented equations over wrappers
  that obscure the paper's steps.
- Record assumptions, seeds, sample membership, failures and negative results.
  No fabricated timing, dates, ground truth, measurements or successful claims.
- Avoid secrets and environment dumps. No external publication, paid services,
  history rewriting or unrelated changes without explicit authorization.
- Future improvements must check observable-label overlap between splits and
  report candidate-pool/feature differences from the historical baseline.

Author source is now accessible through authorized GitHub; read
research/reproduction/author_source_audit.md before fidelity claims. Distinguish
paper-text reconstruction, author measurement aggregation and source-compatible
re-execution. Preserve blank author flags and report each metric denominator.
