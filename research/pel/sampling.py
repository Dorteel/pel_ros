"""Seeded entry sampling, the reproduction adaptation D2."""
import random


def select_entries(entries, max_entries=None, seed=0, subset_size=None):
    """Stable seeded sample, optionally nested; preserve source entry order."""
    for value in (max_entries, subset_size):
        if value is not None and (isinstance(value, bool) or value <= 0):
            raise ValueError("sample sizes must be positive")
    selected = list(entries)
    for size, sampling_seed in ((max_entries, seed), (subset_size, seed + 1000)):
        if size is not None and size < len(selected):
            indices = sorted(random.Random(sampling_seed).sample(range(len(selected)), size))
            selected = [selected[index] for index in indices]
    if not selected:
        raise ValueError("an experiment requires at least one ground-truth entry")
    return selected

