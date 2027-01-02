"""Combine completed saved-ranking evaluations and compare with printed Table 1."""

import argparse
import csv
import hashlib
from collections import defaultdict
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

from evaluation.evaluate import evaluate, read_json

DATASETS = ("coco", "visual_genome")
GRAPHS = ("wikidata", "dbpedia", "yago")
QUERIES = ("S", "S_links", "L", "L_links")
PROCESSES = ("fq", "fc", "fc+fd")
CONDITIONS = tuple(f"{query}|{process}" for query in QUERIES for process in PROCESSES)
KS = (1, 3, 5)
REFERENCE = Path(__file__).resolve().parent / "reference/table1_original_audit.csv"
PAPER_URL = "https://romana.pernisch.ch/assets/pdf/2024_ISWC_Adamik_PEL.pdf#page=14"
PARENT_POLICY = "instance_first_min_english_label"


def reference_cells(path):
    records = list(csv.DictReader(path.open(encoding="utf-8")))
    cells = {}
    for record in records:
        k = int(record["metric"].split("@")[1])
        key = (record["dataset"], f"{record['query']}|{record['process']}", record["graph"], k)
        if key in cells:
            raise ValueError(f"Duplicate published cell {key}")
        value = Decimal(record["published"])
        if not 0 <= value <= 1:
            raise ValueError(f"Invalid published value for {key}")
        cells[key] = record
    expected = {(dataset, condition, graph, k) for dataset in DATASETS
                for condition in CONDITIONS for graph in GRAPHS for k in KS}
    if set(cells) != expected:
        raise ValueError("Reference must contain exactly the 216 Table 1 cells.")
    return cells


def compare(reference, evaluated):
    new = {}
    for row in evaluated:
        if row.get("parent_selection") != PARENT_POLICY:
            raise ValueError("Only the explicitly selected deterministic baseline belongs in this comparison.")
        key = (row["dataset"], row["condition"], row["graph"])
        if key in new:
            raise ValueError(f"Duplicate updated dataset/condition/graph {key}")
        if key[:1] not in [(dataset,) for dataset in DATASETS] or key[1] not in CONDITIONS or key[2] not in GRAPHS:
            raise ValueError(f"Unexpected result group {key}")
        new[key] = row
    records = []
    for dataset in DATASETS:
        for condition in CONDITIONS:
            for graph in GRAPHS:
                key = (dataset, condition, graph)
                values = [Decimal(reference[(*key, k)]["published"]) for k in KS]
                nonmonotone = values != sorted(values)
                row = new.get(key)
                for k, published in zip(KS, values):
                    original = reference[(*key, k)]
                    updated = row[f"hit_at_{k}"] if row is not None else None
                    delta = (Decimal(str(updated)) - published) * 100 if updated is not None else None
                    records.append({
                        "dataset": dataset, "query": condition.split("|")[0],
                        "process": condition.split("|")[1], "graph": graph, "metric": f"hit@{k}",
                        "published": str(published), "updated": updated,
                        "delta_percentage_points": str(delta.quantize(Decimal(".01"), rounding=ROUND_HALF_UP)) if delta is not None else None,
                        "published_triplet_nonmonotone": nonmonotone,
                        "original_archive_same_metric": original["recomputed_same_metric"],
                        "original_archive_observed_n": original["observed_n"],
                        "original_archive_missing_flags": original["missing_flags"],
                        "original_archive_status": original["status"],
                        "updated_status": row["status"] if row else "not_started",
                        "updated_n": row["n"] if row else 80 if dataset == "coco" else 2399,
                        "updated_observed_hits": row[f"observed_hits_{k}"] if row else None,
                        "updated_valid": row["completed"] if row else 0,
                        "updated_failed": row["failed"] if row else 0,
                        "updated_pending": row["pending"] if row else 80 if dataset == "coco" else 2399,
                        "updated_missing_ground_truth": row["missing_ground_truth"] if row else None,
                        "dataset_sha256": row["dataset_sha256"] if row else "",
                        "updated_run": row["run"] if row else "",
                        "updated_endpoint": row["endpoint"] if row else "",
                        "updated_snapshot": row["snapshot_version"] if row else "",
                        "parent_selection": row["parent_selection"] if row else "",
                    })
    return records


def shown(value, places=".01"):
    if value is None:
        return "—"
    return str(Decimal(str(value)).quantize(Decimal(places), rounding=ROUND_HALF_UP))


def delta_text(value):
    if value is None:
        return "—"
    return f"{Decimal(value):+.2f}"


def dataset_title(dataset):
    return "MS COCO" if dataset == "coco" else "Visual Genome"


def graph_title(graph):
    return {"wikidata": "Wikidata", "dbpedia": "DBpedia", "yago": "YAGO"}[graph]


def by_key(records):
    return {(r["dataset"], f"{r['query']}|{r['process']}", r["graph"], int(r["metric"].split("@")[1])): r
            for r in records}


def write_tables(folder, records):
    mapping = by_key(records)
    lines = ["# Updated PEL results", "", "Values are Hit@1 / Hit@3 / Hit@5 from prefixes of the same saved ranking.",
             "— = no complete acquisition for that condition. See comparison.csv for exact fractions and coverage.", ""]
    latex = [r"% Updated PEL baseline; separate from historical paper results.",
             r"% -- indicates incomplete/pending acquisition. No thesis file was modified.",
             r"\begin{table*}[t]", r"\centering",
             r"\caption{Updated perceived-entity linking results. Each value is computed from a fixed dataset and the prefix of one saved ranking.}",
             r"\label{tab:pel-updated}", r"\begin{tabular}{llrrrrrrrrr}", r"\hline",
             r"Query & Process & \multicolumn{3}{c}{Wikidata} & \multicolumn{3}{c}{DBpedia} & \multicolumn{3}{c}{YAGO} \\",
             r" & & @1 & @3 & @5 & @1 & @3 & @5 & @1 & @3 & @5 \\", r"\hline"]
    for dataset in DATASETS:
        lines += [f"## {dataset_title(dataset)}", "", "| Query | Process | " + " | ".join(
            f"{graph_title(g)} @{k}" for g in GRAPHS for k in KS) + " |",
            "|---|---|" + ":---:|" * 9]
        latex.append(r"\multicolumn{11}{c}{" + dataset_title(dataset) + r"} \\")
        for condition in CONDITIONS:
            query, process = condition.split("|")
            values = [mapping[(dataset, condition, graph, k)]["updated"] for graph in GRAPHS for k in KS]
            lines.append("| " + " | ".join([query, process] + [shown(v) for v in values]) + " |")
            q = {"S": "$S$", "S_links": "$S_{\\mathrm{links}}$", "L": "$L$", "L_links": "$L_{\\mathrm{links}}$"}[query]
            p = {"fq": "$f_q$", "fc": "$f_c$", "fc+fd": "$f_c+f_d$"}[process]
            latex.append(" & ".join([q, p] + [shown(v) if v is not None else "--" for v in values]) + r" \\")
        lines.append("")
        latex.append(r"\hline")
    latex += [r"\end{tabular}", r"\end{table}"]
    # Preserve the table* environment end type.
    latex[-1] = r"\end{table*}"
    (folder / "updated_tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (folder / "updated_tables.tex").write_text("\n".join(latex) + "\n", encoding="utf-8")

    comparison = ["# Comparison with the original published Table 1", "",
                  f"[Source: Adamik et al. (2024), Table 1, author PDF page 14]({PAPER_URL}).",
                  "Each cell shows printed → updated (change in percentage points). Changes are descriptive, not a controlled estimate of algorithm improvement; original values are rounded and the updated snapshots and policies differ.",
                  "— = incomplete or pending updated acquisition. † marks an impossible decreasing published cumulative triplet.", ""]
    for dataset in DATASETS:
        for graph in GRAPHS:
            comparison += [f"## {dataset_title(dataset)} · {graph_title(graph)}", "",
                           "| Query | Process | Hit@1 | Hit@3 | Hit@5 |", "|---|---|---:|---:|---:|"]
            for condition in CONDITIONS:
                q,p = condition.split("|")
                cells = [mapping[dataset, condition, graph, k] for k in KS]
                values = []
                for r in cells:
                    old = shown(r["published"])+("†" if r["published_triplet_nonmonotone"] else "")
                    values.append(f"{old} → {shown(r['updated'])} ({delta_text(r['delta_percentage_points'])})")
                comparison.append("| " + " | ".join([q,p,*values]) + " |")
            comparison.append("")
    (folder / "paper_comparison.md").write_text("\n".join(comparison)+"\n", encoding="utf-8")


def write_summary(folder, records, run_dirs, reference):
    groups = defaultdict(list)
    for record in records:
        groups[record["dataset"], record["graph"]].append(record)
    complete_groups = sum(all(row["updated"] is not None for row in group) for group in groups.values())
    lines = ["# PEL experiment comparison", "",
             f"**{complete_groups}/6 graph/dataset groups evaluated completely.** All missing metrics below are explicitly marked, not treated as incorrect links.",
             "", "## Coverage and provenance", "",
             "| Dataset | Knowledge graph | Valid / planned rankings | Failed | Pending | Acquisition |",
             "|---|---|---:|---:|---:|---|"]
    for dataset in DATASETS:
        for graph in GRAPHS:
            group = [r for r in groups[dataset,graph] if r["metric"] == "hit@1"]
            sample = group[0]
            valid = sum(r["updated_valid"] for r in group)
            n = sum(r["updated_n"] for r in group)
            failed = sum(r["updated_failed"] for r in group)
            pending = sum(r["updated_pending"] for r in group)
            snapshot = sample["updated_snapshot"]
            if snapshot == "live":
                snapshot = "Official live Wikidata v2"
            lines.append(f"| {dataset_title(dataset)} | {graph_title(graph)} | {valid:,} / {n:,} | {failed:,} | {pending:,} | {snapshot or 'not started'} |")
    lines += ["", "## Best Hit@1, Hit@3 and Hit@5 by graph and dataset", "",
              "Select the largest value within the twelve conditions for each metric. Tied conditions are retained; incomplete updated groups are not ranked.",
              "", "| Dataset | Graph | Metric | Published best (printed) | Updated best |",
              "|---|---|---|---|---|"]
    def describe_best(rows, field):
        best = max(Decimal(str(row[field])) for row in rows)
        ties = [f"{r['query']}/{r['process']}" for r in rows if Decimal(str(r[field])) == best]
        return shown(best) + " (" + ", ".join(ties) + ")"
    for dataset in DATASETS:
        for graph in GRAPHS:
            group_complete = all(r["updated"] is not None for r in groups[dataset,graph])
            for k in KS:
                metric = f"hit@{k}"
                subset = [r for r in groups[dataset,graph] if r["metric"] == metric]
                lines.append(f"| {dataset_title(dataset)} | {graph_title(graph)} | @{k} | "
                             + describe_best(subset,"published") + " | "
                             + (describe_best(subset,"updated") if group_complete else "—") + " |")
    available = [r for r in records if r["delta_percentage_points"] is not None]
    if available:
        increases = sum(Decimal(r["delta_percentage_points"])>0 for r in available)
        decreases = sum(Decimal(r["delta_percentage_points"])<0 for r in available)
        unchanged = len(available)-increases-decreases
        lines += ["", "## Descriptive changes from the printed values", "",
                  f"Of {len(available)} comparable-by-label cells: {increases} higher, {decreases} lower, {unchanged} unchanged to 0.01 percentage points.",
                  "The differences below use unrounded updated fractions versus the paper's two-decimal printed values, so changes close to zero can reflect original rounding alone.",
                  "", "| Direction | Dataset | Graph | Condition | Metric | Printed | Updated | Δ pp |",
                  "|---|---|---|---|---|---:|---:|---:|"]
        ranked = sorted(available,key=lambda r: Decimal(r["delta_percentage_points"]))
        for direction, subset in [("Largest decreases", ranked[:5]), ("Largest increases", list(reversed(ranked[-5:])))]:
            for r in subset:
                lines.append(f"| {direction} | {dataset_title(r['dataset'])} | {graph_title(r['graph'])} | {r['query']}/{r['process']} | {r['metric']} | {shown(r['published'])} | {shown(r['updated'])} | {delta_text(r['delta_percentage_points'])} |")
    lines += ["", "## Publication audit and limits of comparison", "",
              f"- Original source: Adamik et al., *Advancing Robotic Perception with Perceived-Entity Linking* (ISWC 2024), [Table 1]({PAPER_URL}). All 216 printed cells were independently checked against the author PDF. Reference SHA-256: `{hashlib.sha256(reference.read_bytes()).hexdigest()}`.",
              "- The printed COCO Wikidata L/fq triplet is 0.50, 0.70, 0.65; DBpedia S_links/fc is 0.24, 0.19, 0.56. Both decrease with k and therefore cannot be prefixes of one ranking evaluated on the same denominator.",
              "- The archived COCO query-only file has @1/@5/@10 flags even though the paper prints @1/@3/@5; the same positional values match nearly all printed query-only cells. Separate unordered queries for each LIMIT can also produce changing candidate sequences. The raw original query replies are unavailable. A shifted transfer of numbers from the preceding row is consistent with the DBpedia anomaly, but is not proven. The original paper's historical @3 values must not be reconstructed by relabelling @5.",
              "- The archived final Visual Genome aggregates match the printed table to two decimals, but 27 L_links cells have only 59 or 60 observed rows, rather than all 2,399; the updated evaluation keeps all 2,399 entries in each denominator.",
              "- New ground truth is pinned to the original author datasets (80 COCO entries, 2,399 Visual Genome entries). Missing ground-truth entities contribute zero with fixed denominator; query failures and pending rankings are separately counted, not silently counted as misses. Each Hit@k is derived from one ranking prefix, so every complete triplet must be monotone.",
              "- The new baseline uses original candidate query families grouped into separately limited subqueries, numeric outgoing-link sorting for pooled candidate selection, deduplication, deterministic name selection before truncation, and max WordNet path similarity over noun senses. The approved parent rule chooses the minimum English instance-class label or, if absent, the minimum subclass label. The historical parent LIMIT 1 was unordered. Raw candidate order in query families without ORDER BY remains unspecified; saved raw responses and ranking prefixes make each recorded execution replayable.",
              "- Wikidata is acquired from the official v2 QLever live endpoint, not the original 2024 service or a frozen local snapshot. YAGO uses verified 4.6 graph files excluding RDF-star metadata and rejected-fact logs. DBpedia uses the archived DICE December 2022 snapshot with audited percent-encoding of forbidden raw IRIREF characters. Releases and acquisition engines differ, so deltas cannot isolate the cause of the historical errors or demonstrate controlled algorithmic improvement.",
              "- The updated tables are a defensible, fresh baseline. They are not an exact reproduction of all historical measurements or a silent correction of the published paper. Keep both versions and describe the method/data changes in any thesis or publication update.",
              "", "## Exact updated run manifests", ""]
    for directory in run_dirs:
        manifest = read_json(directory/"manifest.json")
        graph = manifest["graphs"][0]
        snapshot = manifest.get("local_snapshot") or {}
        lines += [f"- **{graph_title(graph['name'])}**: `{directory.name}`; {graph['endpoint']}; "
                  f"{graph.get('parent_selection')}; {manifest['status']}; snapshot {snapshot.get('snapshot_version','live')}; started {manifest['started_at']}."]
        repair = snapshot.get("iri_repair")
        if repair:
            lines.append(f"  - DBpedia repair audit: {repair['repaired_iri_occurrences']:,} IRI occurrences across {repair['repaired_lines']:,} lines; {repair['input_lines']:,} input and {repair['output_lines']:,} output lines.")
    (folder/"summary.md").write_text("\n".join(lines)+"\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--paper", type=Path, default=REFERENCE)
    parser.add_argument("--run-dir", type=Path, nargs="+", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--require-complete", action="store_true")
    args = parser.parse_args(argv)
    paper = args.paper.resolve()
    run_dirs = [p.resolve() for p in args.run_dir]
    records = compare(reference_cells(paper), [row for run in run_dirs for row in evaluate(run)])
    missing = sum(r["updated"] is None for r in records)
    if args.require_complete and missing:
        parser.error(f"{missing} of 216 updated table cells are not complete.")
    folder = args.output_dir.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    with (folder/"comparison.csv").open("x", encoding="utf-8", newline="") as stream:
        writer=csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    write_tables(folder, records)
    write_summary(folder, records, run_dirs, paper)
    with ZipFile(folder/"pel_tables_and_comparison.zip", "x", ZIP_DEFLATED) as archive:
        for filename in ("updated_tables.tex", "updated_tables.md", "comparison.csv",
                         "paper_comparison.md", "summary.md"):
            archive.write(folder/filename, arcname=filename)
    print(f"{216-missing}/216 updated cells available; tables written to {folder}")


if __name__ == "__main__":
    main()
