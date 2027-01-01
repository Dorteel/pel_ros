# Clean PEL baseline

This is a new, independent starting point in the same Git repository. The
previous PEL implementations, archived measurements and ROS code remain in the
other worktree and historical branches. No historical results are modified.

## Four checkpoints

1. **Prepare data** (`data/`): record the exact input dataset and ground truth.
2. **Prepare algorithm** (`algorithm/`): define the mapping from input to a
   ranked sequence of candidate entities.
3. **Run** (`runs/`): store the actual candidate rankings, configuration,
   provenance and failures. Do not query separately for each evaluation k.
4. **Evaluate** (`evaluation/`): derive hit@k from prefixes of the same stored
   ranking. Log denominators and missing/failed entries explicitly.

We will implement each checkpoint together, starting with the input data.
This scaffold contains no new measurements or claims of reproduction.
