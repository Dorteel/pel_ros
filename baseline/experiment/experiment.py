"""Run the PEL experiment and save complete candidate rankings, not metrics."""

import argparse
import hashlib
import json
import math
import sys
from dataclasses import asdict
from datetime import datetime, timezone
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
from urllib.parse import urlsplit

from algorithm.knowledge_graph import Wikidata, YAGO
from algorithm.pel import PerceivedEntityLinker
from algorithm.queries import positive_limit
from algorithm.query_client import QueryFailure, ReplayClient
from experiment.checkpoint import Checkpoint
from experiment.conditions import CONDITIONS
from experiment.dataset import Dataset
from experiment.graph_configuration import (
    DBpediaWithSmallParentBatches, HistoricalWikidata, HistoricalDBpedia,
    HistoricalYAGO, LocalHistoricalDBpedia, LocalHistoricalYAGO,
    BatchedHistoricalWikidata, DeterministicHistoricalWikidata,
    DeterministicHistoricalDBpedia, DeterministicHistoricalYAGO, graph_metadata,
)
from experiment.run_store import RunStore
from experiment.request_client import RetryingLiveRecordingClient


BASELINE = Path(__file__).resolve().parents[1]
DATASETS = ("coco", "visual_genome")
KNOWLEDGE_GRAPHS = (Wikidata, DBpediaWithSmallParentBatches, YAGO)
HISTORICAL_GRAPHS = (HistoricalWikidata, HistoricalDBpedia, HistoricalYAGO)
LOCAL_GRAPHS = (LocalHistoricalDBpedia, LocalHistoricalYAGO)
DETERMINISTIC_LOCAL_GRAPHS = (DeterministicHistoricalDBpedia, DeterministicHistoricalYAGO)


def load_local_snapshot(path):
    snapshot = json.loads(path.read_text(encoding="utf-8"))
    endpoint = urlsplit(snapshot["endpoint"])
    if (
        snapshot["graph"] not in {graph.name for graph in LOCAL_GRAPHS}
        or endpoint.scheme != "http"
        or endpoint.hostname != "127.0.0.1"
        or endpoint.port is None
        or endpoint.username is not None
        or endpoint.query or endpoint.fragment
    ):
        raise ValueError("A local snapshot must select DBpedia or YAGO on a loopback endpoint.")
    if not snapshot.get("verified_inputs") or not snapshot.get("index_image"):
        raise ValueError("Local snapshot needs verified input and engine provenance.")
    return snapshot


def graph_classes_for(query_style: str):
    return HISTORICAL_GRAPHS if query_style == "historical" else KNOWLEDGE_GRAPHS


class Experiment:
    def __init__(self, datasets, knowledge_graphs, conditions, store, linker_settings):
        self.datasets = datasets
        self.knowledge_graphs = knowledge_graphs
        self.conditions = conditions
        self.store = store
        self.linker_settings = linker_settings
        self.checkpoint_client = ReplayClient(store.directory / "queries")
        self.continue_on_query_failure = store.manifest.get(
            "continue_on_query_failure", False
        )

    def run(self) -> bool:
        try:
            for dataset in self.datasets:
                for graph in self.knowledge_graphs:
                    print(f"{dataset.name} / {graph.name}", flush=True)
                    linker = PerceivedEntityLinker(graph, **self.linker_settings)

                    for entry in dataset.entries:
                        for condition_class in self.conditions:
                            condition = condition_class(linker)
                            key = (dataset.name, graph.name, entry.index, condition.name)
                            if key in self.store.checkpoint_records:
                                self.restore_checkpoint(graph, condition, entry, key)
                                continue
                            self.store.start_condition(dataset, graph, entry, condition)
                            try:
                                ranking = condition.run(entry.label)
                            except QueryFailure as error:
                                self.store.save_failure(
                                    dataset, graph, entry, condition, error
                                )
                                # Persistent throttling is endpoint-wide, not a
                                # linking miss for every remaining condition.
                                query_error = getattr(error, "query_error", {}) or {}
                                throttled = query_error.get("type") == "rate_limit"
                                if self.continue_on_query_failure and not throttled:
                                    print(
                                        f"Query failure: {graph.name} / {entry.label} / "
                                        f"{condition.name}: {error}",
                                        file=sys.stderr, flush=True,
                                    )
                                    continue
                                self.store.finish("incomplete")
                                print(f"Stopped: {error}", file=sys.stderr, flush=True)
                                return False
                            except Exception as error:
                                # Preserve unexpected errors, then surface them.
                                self.store.save_failure(
                                    dataset, graph, entry, condition, error
                                )
                                raise

                            self.store.save_ranking(
                                dataset, graph, entry, condition, ranking
                            )

                        if (entry.index + 1) % 10 == 0:
                            print(
                                f"  {entry.index + 1}/{len(dataset.entries)}",
                                flush=True,
                            )
        except KeyboardInterrupt:
            self.store.finish("interrupted")
            raise
        except Exception:
            self.store.finish("failed")
            raise

        complete = self.store.manifest["failed_rankings"] == 0
        self.store.finish("complete" if complete else "incomplete")
        return complete


    def restore_checkpoint(self, graph, condition, entry, key):
        """Rehydrate shared caches from raw recordings, never from the network."""
        live_client = graph.client
        graph.client = self.checkpoint_client
        try:
            ranking = condition.run(entry.label)
        finally:
            graph.client = live_client
        actual = json.loads(json.dumps([asdict(candidate) for candidate in ranking]))
        expected = self.store.checkpoint_records[key]["ranking"]
        if actual != expected:
            raise ValueError(f"Checkpoint replay differs from saved ranking: {key}")


def code_digests() -> dict:
    paths = sorted((BASELINE / "algorithm").glob("*.py"))
    paths += sorted((BASELINE / "experiment").glob("*.py"))
    return {
        str(path.relative_to(BASELINE)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in paths
    }


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("live", "replay"))
    parser.add_argument("--resume", type=Path, help="Continue a stopped live run")
    parser.add_argument("--local-snapshot", type=Path, help="Verified local index provenance JSON")
    parser.add_argument(
        "--wikidata-endpoint",
        choices=("https://query.wikidata.org/sparql", "https://query-next.wikidata.org/sparql"),
        help="Select the official Wikimedia v1 or v2 public endpoint (recorded in the run)",
    )
    parser.add_argument("--query-style", choices=("historical", "corrected"))
    parser.add_argument(
        "--historical-batching", action="store_true", default=None,
        help="Group the original individually limited subqueries on official Wikidata v2",
    )
    parser.add_argument(
        "--deterministic-parents", action="store_true", default=None,
        help="Use original retrieval families, grouped queries and deterministic instance-first English parent selection",
    )
    parser.add_argument("--dataset", nargs="+", choices=DATASETS)
    parser.add_argument(
        "--graph", nargs="+", choices=[graph.name for graph in KNOWLEDGE_GRAPHS],
    )
    parser.add_argument(
        "--condition", nargs="+", choices=[condition.name for condition in CONDITIONS],
    )
    parser.add_argument(
        "--entry-limit", type=int, help="Use the first N entries per dataset"
    )
    parser.add_argument("--name-limit", type=int)
    parser.add_argument("--retrieval-limit", type=int)
    parser.add_argument("--class-limit", type=int)
    parser.add_argument("--run-dir", type=Path, help="New output directory")
    parser.add_argument(
        "--recordings", type=Path, help="Existing query directory for replay"
    )
    parser.add_argument(
        "--user-agent", help="Required for live requests; identify the researcher"
    )
    parser.add_argument("--interval-seconds", type=float)
    parser.add_argument("--timeout-seconds", type=float)
    parser.add_argument("--max-attempts", type=int)
    parser.add_argument("--retry-delay-seconds", type=float)
    parser.add_argument(
        "--continue-on-query-failure", action=argparse.BooleanOptionalAction,
        default=None, help="Record failed live queries separately and continue",
    )
    return parser


def main(argv=None) -> int:
    parser = make_parser()
    args = parser.parse_args(argv)
    if args.resume is not None:
        return resume_experiment(parser, args)
    if args.mode is None:
        parser.error("Choose --mode live/replay or --resume a stopped run.")
    local_snapshot = None
    if args.local_snapshot is not None:
        if args.wikidata_endpoint is not None:
            parser.error("A local snapshot cannot override a remote Wikidata endpoint.")
        try:
            local_snapshot = load_local_snapshot(args.local_snapshot)
        except (OSError, KeyError, ValueError) as error:
            parser.error(str(error))
        if args.query_style not in (None, "historical"):
            parser.error("The local snapshot baseline uses the historical query families.")
        if args.graph is not None and args.graph != [local_snapshot["graph"]]:
            parser.error("Choose the graph described by the local snapshot.")
        args.graph = [local_snapshot["graph"]]
        args.query_style = "historical"
    args.query_style = args.query_style or "corrected"
    args.dataset = args.dataset or DATASETS
    args.graph = args.graph or [graph.name for graph in KNOWLEDGE_GRAPHS]
    if args.wikidata_endpoint is not None and "wikidata" not in args.graph:
        parser.error("Select Wikidata to use --wikidata-endpoint.")
    if args.historical_batching and (
        args.query_style != "historical" or args.graph != ["wikidata"]
        or args.wikidata_endpoint != "https://query-next.wikidata.org/sparql"
        or local_snapshot is not None
    ):
        parser.error("Historical batching requires the official Wikidata v2 endpoint and historical query style.")
    args.condition = args.condition or [condition.name for condition in CONDITIONS]
    args.name_limit = 5 if args.name_limit is None else args.name_limit
    args.retrieval_limit = 5 if args.retrieval_limit is None else args.retrieval_limit
    args.class_limit = 1 if args.class_limit is None else args.class_limit
    if args.deterministic_parents and (
        args.query_style != "historical" or args.class_limit != 1
        or (local_snapshot is None and (
            args.graph != ["wikidata"]
            or args.wikidata_endpoint != "https://query-next.wikidata.org/sparql"
        ))
    ):
        parser.error("Deterministic parents require historical retrieval, class_limit=1, and a local QLever snapshot or official Wikidata v2.")
    args.interval_seconds = (0 if local_snapshot else 60) if args.interval_seconds is None else args.interval_seconds
    args.timeout_seconds = 30 if args.timeout_seconds is None else args.timeout_seconds
    args.max_attempts = 3 if args.max_attempts is None else args.max_attempts
    args.retry_delay_seconds = 2 if args.retry_delay_seconds is None else args.retry_delay_seconds
    linker_settings = {
        "name_limit": args.name_limit,
        "retrieval_limit": args.retrieval_limit,
        "class_limit": args.class_limit,
    }
    try:
        for limit in linker_settings.values():
            positive_limit(limit)
        if args.entry_limit is not None:
            positive_limit(args.entry_limit)
    except ValueError as error:
        parser.error(str(error))

    if args.mode == "replay":
        if args.continue_on_query_failure:
            parser.error("Replay must stop on missing or failed recordings.")
        if args.recordings is None or not args.recordings.is_dir():
            parser.error("Replay requires an existing --recordings directory.")
        if args.user_agent is not None:
            parser.error("A user agent is only used in live mode.")
    else:
        if not args.user_agent or not args.user_agent.strip():
            parser.error("Live mode requires --user-agent.")
        if args.recordings is not None:
            parser.error("Live mode always creates a fresh recording directory.")
        if not (
            math.isfinite(args.interval_seconds) and args.interval_seconds >= (0 if local_snapshot else 0.5)
            and math.isfinite(args.timeout_seconds) and args.timeout_seconds > 0
        ):
            parser.error("Remote requests require at least 0.5 seconds; local requests require nonnegative spacing and positive timeout.")

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    run_directory = (
        args.run_dir or BASELINE / "runs" / f"{timestamp}-{args.mode}"
    ).resolve()
    if run_directory.exists():
        parser.error("The run directory already exists; choose a fresh one.")

    datasets = [
        Dataset(BASELINE / "data" / "ground_truth" / f"{name}.json", args.entry_limit)
        for name in dict.fromkeys(args.dataset)
    ]
    if args.mode == "live":
        recordings = run_directory / "queries"
        client = RetryingLiveRecordingClient(
            recordings, args.user_agent, args.interval_seconds, args.timeout_seconds,
            args.max_attempts, args.retry_delay_seconds,
        )
    else:
        recordings = args.recordings.resolve()
        client = ReplayClient(recordings)

    if local_snapshot:
        local_graph_classes = DETERMINISTIC_LOCAL_GRAPHS if args.deterministic_parents else LOCAL_GRAPHS
        graphs = [
            graph(client, endpoint=local_snapshot["endpoint"])
            for graph in local_graph_classes if graph.name in args.graph
        ]
    else:
        graph_classes = (
            (DeterministicHistoricalWikidata,) if args.deterministic_parents
            else (BatchedHistoricalWikidata,) if args.historical_batching
            else graph_classes_for(args.query_style)
        )
        graphs = [
            graph(client, endpoint=args.wikidata_endpoint)
            if graph.name == "wikidata" and args.wikidata_endpoint is not None
            else graph(client)
            for graph in graph_classes
            if graph.name in args.graph
        ]
    conditions = [
        condition for condition in CONDITIONS if condition.name in args.condition
    ]
    try:
        nltk_version = version("nltk")
    except PackageNotFoundError:
        nltk_version = None

    configuration = {
        "mode": args.mode,
        "acquisition": "local_snapshot" if local_snapshot else "remote_endpoint",
        "local_snapshot": local_snapshot,
        "continue_on_query_failure": bool(args.continue_on_query_failure),
        "query_style": args.query_style,
        "recordings": "queries" if args.mode == "live" else str(recordings),
        "graphs": [graph_metadata(graph) for graph in graphs],
        "conditions": [condition.name for condition in conditions],
        "linker_settings": linker_settings,
        "planned_rankings": sum(len(dataset.entries) for dataset in datasets)
        * len(graphs) * len(conditions),
        "python_version": sys.version,
        "nltk_version": nltk_version,
        "wordnet_corpus": "wordnet31",
        "source_sha256": code_digests(),
    }
    if args.mode == "live":
        configuration["request_settings"] = {
            "user_agent": args.user_agent,
            "interval_seconds": args.interval_seconds,
            "timeout_seconds": args.timeout_seconds,
            "max_attempts": args.max_attempts,
            "retry_delay_seconds": args.retry_delay_seconds,
        }

    store = RunStore(run_directory, datasets, configuration)
    print(f"Run directory: {run_directory}", flush=True)
    experiment = Experiment(datasets, graphs, conditions, store, linker_settings)
    return 0 if experiment.run() else 2


def resume_experiment(parser, args) -> int:
    if any(value is not None for value in (
        args.mode, args.query_style, args.dataset, args.name_limit, args.local_snapshot,
        args.retrieval_limit, args.class_limit, args.recordings, args.user_agent,
        args.wikidata_endpoint, args.historical_batching, args.deterministic_parents,
    )):
        parser.error("Resume inherits the frozen dataset files, graph endpoints, linker limits and user agent.")
    try:
        checkpoint = Checkpoint(args.resume, code_digests(), args.condition, args.graph, args.entry_limit)
        previous = checkpoint.manifest
        local_snapshot = previous.get("local_snapshot")
        settings = dict(previous["request_settings"])
        settings["max_attempts"] = settings.get("max_attempts", 3) if args.max_attempts is None else args.max_attempts
        settings["retry_delay_seconds"] = settings.get("retry_delay_seconds", 2) if args.retry_delay_seconds is None else args.retry_delay_seconds
        if args.interval_seconds is not None:
            settings["interval_seconds"] = args.interval_seconds
        if args.timeout_seconds is not None:
            settings["timeout_seconds"] = args.timeout_seconds
        if not (
            math.isfinite(settings["interval_seconds"]) and settings["interval_seconds"] >= (0 if local_snapshot else 0.5)
            and math.isfinite(settings["timeout_seconds"]) and settings["timeout_seconds"] > 0
        ):
            raise ValueError("Resume requires valid request timing and at least 0.5 seconds.")
        try:
            nltk_version = version("nltk")
        except PackageNotFoundError:
            nltk_version = None
        if nltk_version != previous["nltk_version"]:
            raise ValueError("NLTK version differs from the original run.")
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    directory = (args.run_dir or BASELINE / "runs" / f"{timestamp}-continued-live").resolve()
    if directory.exists():
        parser.error("Choose a new continuation directory.")
    client = RetryingLiveRecordingClient(directory / "queries", **settings)
    query_style = previous.get("query_style", "corrected")
    graph_classes = {
        graph.name: graph
        for graph in (LOCAL_GRAPHS if local_snapshot else graph_classes_for(query_style))
    }
    for graph in checkpoint.graphs:
        if graph.get("parent_selection") == "instance_first_min_english_label":
            deterministic = {
                "wikidata": DeterministicHistoricalWikidata,
                "dbpedia": DeterministicHistoricalDBpedia,
                "yago": DeterministicHistoricalYAGO,
            }
            graph_classes[graph["name"]] = deterministic[graph["name"]]
        elif graph.get("label_candidate_syntax") == "historical_grouped_subqueries":
            graph_classes["wikidata"] = BatchedHistoricalWikidata
    graphs = [
        graph_classes[graph["name"]](client, endpoint=graph["endpoint"])
        for graph in checkpoint.graphs
    ]
    condition_classes = {condition.name: condition for condition in CONDITIONS}
    conditions = [condition_classes[name] for name in checkpoint.conditions]
    configuration = {
        "mode": "live",
        "acquisition": "local_snapshot" if local_snapshot else "remote_endpoint",
        "local_snapshot": local_snapshot,
        "continue_on_query_failure": (
            previous.get("continue_on_query_failure", False)
            if args.continue_on_query_failure is None
            else args.continue_on_query_failure
        ),
        "query_style": query_style,
        "recordings": "queries",
        "graphs": [graph_metadata(graph) for graph in graphs],
        "conditions": checkpoint.conditions,
        "linker_settings": previous["linker_settings"],
        "planned_rankings": checkpoint.planned_rankings,
        "python_version": sys.version,
        "nltk_version": nltk_version,
        "wordnet_corpus": previous["wordnet_corpus"],
        "source_sha256": code_digests(),
        "request_settings": settings,
        "resumed_from": checkpoint.directory.name,
        "checkpoint_may_have_gaps": checkpoint.may_have_gaps,
        "checkpoint_rankings_sha256": checkpoint.rankings_sha256,
        "reused_rankings": len(checkpoint.completed),
        "reused_queries": len(checkpoint.successful_queries),
    }
    store = RunStore(directory, checkpoint.datasets, configuration)
    try:
        checkpoint.seed(store)
    except Exception:
        store.finish("failed")
        raise
    print(f"Continuation: {directory}", flush=True)
    print(f"Reused {len(checkpoint.completed)} rankings and "
          f"{len(checkpoint.successful_queries)} query recordings.", flush=True)
    experiment = Experiment(
        checkpoint.datasets, graphs, conditions, store, previous["linker_settings"]
    )
    return 0 if experiment.run() else 2


if __name__ == "__main__":
    raise SystemExit(main())
