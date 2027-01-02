# Experiment checkpoint

`experiment.py` iterates through datasets, knowledge graphs, entries, and all
selected conditions. It sends only the label to the algorithm and saves one
complete ordered ranking per entry, graph and condition. Evaluation is separate.

From `baseline/`, view all options:

```bash
python -m experiment.experiment --help
```

A small new live acquisition (requires a descriptive research user agent):

```bash
python -m experiment.experiment --mode live --dataset coco --graph wikidata \
  --entry-limit 1 --condition 'S|fq' --user-agent 'PEL research (contact: YOUR_EMAIL)'
```

Replay the same recorded query offline into a **new** run directory:

```bash
python -m experiment.experiment --mode replay --dataset coco --graph wikidata \
  --entry-limit 1 --condition 'S|fq' --recordings runs/YOUR-LIVE-RUN/queries
```

Omit dataset, graph, condition, and entry-limit filters for the full experiment.
Live mode defaults to 60 seconds between new requests to the same endpoint.
For a bounded pilot, use `--interval-seconds 0.5` explicitly. Each endpoint
gets its own adaptive cooldown; HTTP 429/503 triggers doubled spacing or
longer according to Retry-After, with a conservative 60-second cooldown for
throttling without a header. Cooldowns persist across checkpoints. The published
[Wikidata query service limits](https://www.mediawiki.org/wiki/Wikidata_Query_Service/User_Manual/en)
are processing-time based and may change; stop immediately on throttling.
Transient failures receive up to three attempts with bounded backoff (configurable
with `--max-attempts` and `--retry-delay-seconds`). Respect Retry-After; known
query errors, incomplete results, and persistent failures stop the run by default. With `--continue-on-query-failure`, live runs save these separately and move to the next condition; the final status remains incomplete if any acquisition failed. Replay also stops at the first missing or failed
recording; it never falls back to the network. A different run always gets a new
directory. To run conditions with WordNet, use NLTK and the WordNet 3.1 corpus.

A run contains:

- `manifest.json`: exact dataset hashes, selected inputs, conditions, endpoint
  and algorithm settings, source hashes, environment and completion status.
- `datasets/`: byte-for-byte copies of the input datasets for later evaluation.
- `rankings.jsonl`: one record per completed or failed condition execution. A
  successful empty ranking is `[]`; a failed acquisition has `ranking: null`.
  The entry's index, label and synset identify its original denominator row.
- `queries/`: original query/response records in live mode. Replay references
  the immutable recording directory used as its source in the manifest.

The manifest is finalized on normal completion, acquisition failure or
interruption. A process killed abruptly can leave `status: running`; the saved
rows are still inspectable, but are not a complete experiment. None of these
records contains hit@k or claims to reproduce the changing 2024 endpoints.

## Local dashboard

In a separate terminal, from `baseline/`:

```bash
python -m experiment.dashboard
```

Open <http://127.0.0.1:8765/> on the experiment computer. The dashboard is
read-only, binds only to localhost, lists the runs in `runs/`, and refreshes
every two seconds. It shows the current condition, acquisition progress,
recent rankings and failures, elapsed time, and per-dataset/graph completion.
The runner writes `progress.json` atomically before and after each condition.
No external packages or new knowledge-graph requests are needed. Stop the
dashboard with Ctrl+C; the experiment continues independently.

## Resume a stopped live run

```bash
python -m experiment.experiment --resume runs/YOUR-STOPPED-RUN
```

This creates a **new continuation directory**. The original run, including its
failed requests, remains unchanged. The continuation copies intact successful
query recordings and completed rankings, then reconstructs the algorithm's
shared caches by replaying completed conditions offline and comparing the
result against the saved rankings. Only unfinished conditions request new data.
The manifest identifies the source run, hash of its rankings, and reused counts.
Resume refuses a running/completed run or changed algorithm/dataset. It honors
recorded Retry-After limits before issuing any new request.

To drop conditions that failed before producing any successful rankings, pass
an explicit subset, e.g.:

```bash
python -m experiment.experiment --resume runs/YOUR-STOPPED-RUN \
  --condition 'S|fq' 'S|fc' 'S|fc+fd' 'L|fq' 'L|fc' 'L|fc+fd'
```

You can change only request timing (`--interval-seconds`, `--timeout-seconds`)
when resuming. Datasets, graph endpoints, and algorithm settings are inherited.
This preserves the existing observations but does not claim that subsequent
live acquisitions use the same historical KG snapshot.

DBpedia parent lookups are limited to five entities per request by the
experiment's transport configuration. Each entity still receives the same
independent class-label limit, and partial HTTP results remain failures.

DBpedia L candidate searches are sent individually to avoid a Virtuoso UNION
error, while preserving the original per-name limit. Retried failed responses
are archived under `queries/attempts/`; `queries/timings.jsonl` separates
client waiting from observed request time.

## Historical versus corrected queries

The four original retrieval queries and the two original class-label templates
are preserved in `historical_queries.py` from author commit
`b57cba56cec75a7f2416ee9e4a91fa3170c38821`. Select them explicitly with:

```bash
python -m experiment.experiment --mode live --query-style historical \
  --dataset coco --entry-limit 1 --user-agent 'PEL research (contact: YOUR_EMAIL)' \
  --interval-seconds 2 --timeout-seconds 65
```

This mode submits the original flat literal UNION queries individually, rather
than using rewritten aggregate subqueries or batching. Original parent queries
use their OPTIONAL patterns and limits. It still uses the clean algorithm's
candidate selection, numeric pooled ordering, deduplication, disambiguation,
replay, and checkpointing; it is a historical-query baseline, **not** a claim of
byte-identical historical pipeline reproduction. The original link query may
multiply counts when more than one literal/predicate match occurs. The default
`--query-style corrected` uses distinct matched entities before counting links;
results of the two modes must never be merged. Resume inherits this choice.

To keep collecting rankings despite endpoint errors, add
`--continue-on-query-failure` to a new live run or a continuation. Rows with
`status: "failed"` and `error_kind: "query_failure"` have no ranking and are
not algorithm misses. The canonical failed query response is reused without
another network request in the same run; a new continuation can retry it
while preserving every successful ranking, including those after earlier
failures. Unexpected programming errors still stop the run.

To expand a pilot without repeating successful requests, use
`--resume PILOT --graph wikidata --entry-limit 80 --run-dir NEW_RUN`.
The original frozen dataset hash and graph endpoint remain unchanged.
The new manifest lists only the retained graphs and expanded entry count;
other graphs remain untouched in the original run.

For a local snapshot, use `--mode live --local-snapshot SNAPSHOT.json
--dataset coco --interval-seconds 0 --timeout-seconds 120`. This is a separate
acquisition source; only loopback endpoints are accepted. The JSON manifest
records the graph name, local endpoint, indexed verified input hashes, and
engine image. Historical SPARQL query families retain their matching and
counting semantics, with explicit RDF/RDFS prefixes for QLever. Do not mix
local snapshot results with remote endpoint recordings.

## Deterministic parent selection on QLever (updated baseline)

This opt-in experiment retains the original four candidate query families and
their independently limited retrieval subqueries, grouped into fewer requests.
For each candidate, retrieve English parent labels in a single grouped query,
choosing `MIN(STR(?classLabel))` within each relation. Prefer direct instance
relations (Wikidata P31 / RDF type); if there is no English label, fall back
to direct subclass relationships (Wikidata P279 / RDFS subclass). If neither
exists, the parent list is empty. This policy explicitly replaces the old
unordered LIMIT 1 choice and is recorded as `instance_first_min_english_label`
in every graph's manifest. It is not described as an exact historical
reproduction. Candidate query families with no historical ORDER BY can still
return an arbitrary permitted subset; saved rankings and raw responses fix
each observed execution.

For the official Wikidata v2 endpoint, with both datasets in order:

```bash
python -m experiment.experiment --mode live --query-style historical \
  --graph wikidata --wikidata-endpoint https://query-next.wikidata.org/sparql \
  --deterministic-parents --dataset coco visual_genome --interval-seconds 1 \
  --timeout-seconds 65 --continue-on-query-failure --user-agent 'PEL research (contact: YOUR_EMAIL)'
```

For YAGO or DBpedia, use the same policy with the local verified snapshot:

```bash
python -m experiment.experiment --mode live --local-snapshot SNAPSHOT.json \
  --deterministic-parents --dataset coco visual_genome --interval-seconds 0 \
  --timeout-seconds 120 --continue-on-query-failure --user-agent PEL-local-snapshot/1.0
```

Wikidata's [official API documentation](https://www.wikidata.org/wiki/Wikidata:SPARQL_query_service/API)
describes the v2 endpoint and the current access policy. Do not mix v1/v2
results or the historical vs deterministic parent policies. All checked
acquisitions use one sequential request stream with adaptive retries.
