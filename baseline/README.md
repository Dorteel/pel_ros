# Clean PEL baseline

This is a new, independent starting point in the same Git repository. The
previous PEL implementations, archived measurements and ROS code remain in the
other worktree and historical branches. No historical results are modified.

## Four checkpoints

1. **Prepare data** (`data/`): record the exact input dataset and ground truth.
2. **Prepare algorithm** (`algorithm/`): define the mapping from input to a
   ranked sequence of candidate entities. Define experimental combinations in
   `experiment/conditions.py`.
3. **Run** (`experiment/`): execute the conditions and store actual candidate
   rankings, configuration, provenance and failures in `runs/`. Do not query
   separately for each evaluation k.
4. **Evaluate** (`evaluation/`): derive hit@k from prefixes of the same stored
   ranking. Log denominators and missing/failed entries explicitly.

The data, algorithm, experiment runner and evaluator are implemented. Live
and frozen-snapshot executions preserve raw observations and provenance in
`runs/`; evaluated metrics belong in `results/`. Current executions are
not an assertion of exact historical reproduction. See `experiment/README.md`
and `evaluation/README.md` for commands.

## Completed evaluation (January 2027)

See [revised results and recorded runs](results/README.md): 89,244 valid rankings,
all 216 table cells, complete saved query responses for offline replay, and
comparison with the original publication. The revised method and graph sources
are distinct from the historical experiment.
