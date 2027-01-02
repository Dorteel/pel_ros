"""Read-only localhost dashboard for monitoring PEL experiment runs."""

import argparse
import json
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit


RUNS_DIRECTORY = Path(__file__).resolve().parents[1] / "runs"
ASSETS = Path(__file__).with_name("dashboard_assets")
KNOWLEDGE_GRAPHS_DIRECTORY = Path.home() / "data" / "knowledge_graphs"


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def available_runs(root: Path) -> list[dict]:
    runs = []
    for directory in root.iterdir():
        if directory.is_symlink() or not directory.is_dir():
            continue
        manifest_path = directory / "manifest.json"
        if manifest_path.is_symlink():
            continue
        try:
            manifest = read_json(manifest_path)
        except (OSError, ValueError):
            continue
        runs.append({
            "name": directory.name,
            "mode": manifest.get("mode"),
            "acquisition": manifest.get("acquisition"),
            "status": manifest.get("status"),
            "started_at": manifest.get("started_at", ""),
        })
    return sorted(runs, key=lambda run: run["started_at"], reverse=True)


def recent_rankings(path: Path, limit: int = 20) -> list[dict]:
    """Read only the tail, ignoring a partially written final record."""
    if not path.is_file() or path.is_symlink():
        return []
    with path.open("rb") as file:
        file.seek(0, 2)
        size = file.tell()
        start = max(0, size - 512 * 1024)
        file.seek(start)
        data = file.read()
    lines = data.split(b"\n")
    if start:
        lines = lines[1:]
    records = []
    for line in lines[:-1][-limit:]:
        try:
            records.append(json.loads(line))
        except (ValueError, UnicodeDecodeError):
            continue
    return list(reversed(records))


def run_snapshot(root: Path, name: str) -> dict:
    if not name or Path(name).name != name or name in (".", ".."):
        raise FileNotFoundError("Unknown run")
    directory = root / name
    if directory.is_symlink() or not directory.is_dir():
        raise FileNotFoundError("Unknown run")
    manifest_path = directory / "manifest.json"
    if manifest_path.is_symlink():
        raise FileNotFoundError("Unknown run")
    manifest = read_json(manifest_path)
    progress_path = directory / "progress.json"
    progress = {}
    if progress_path.is_file() and not progress_path.is_symlink():
        progress = read_json(progress_path)
    query_directory = directory / "queries"
    recorded_queries = 0 if manifest.get("mode") == "live" else None
    if query_directory.is_dir() and not query_directory.is_symlink():
        recorded_queries = sum(1 for path in query_directory.glob("*.json"))
    return {
        "name": name,
        "mode": manifest.get("mode"),
        "acquisition": manifest.get("acquisition"),
        "status": progress.get("status", manifest.get("status")),
        "started_at": manifest.get("started_at"),
        "finished_at": manifest.get("finished_at"),
        "updated_at": progress.get("updated_at"),
        "planned_rankings": manifest.get("planned_rankings", 0),
        "completed_rankings": progress.get(
            "completed_rankings", manifest.get("completed_rankings", 0)
        ),
        "failed_rankings": progress.get(
            "failed_rankings", manifest.get("failed_rankings", 0)
        ),
        "recorded_queries": recorded_queries,
        "current": progress.get("current"),
        "groups": progress.get("groups", []),
        "recent": recent_rankings(directory / "rankings.jsonl"),
    }


def graph_setup_snapshot(root: Path) -> list[dict]:
    """Report only the three known snapshot downloads and local build stages."""
    result = []
    for graph, index_name in (
        ("yago", "yago-4.6"), ("dbpedia", "dbpedia-2022-12-dice"), ("wikidata", None),
    ):
        try:
            manifest = read_json(root / f"{graph}-download-manifest.json")
            download = read_json(root / f"{graph}-download-manifest-status.json")
        except (OSError, ValueError):
            continue
        total = sum(item["bytes"] for item in manifest)
        acquired = 0
        for item in manifest:
            path = root / item["path"]
            if not path.resolve().is_relative_to(root.resolve()):
                continue
            partial = path.with_name(path.name + ".part")
            for candidate in (path, partial):
                try:
                    acquired += min(item["bytes"], candidate.stat().st_size)
                    break
                except OSError:
                    pass
        status = {
            "graph": graph, "download_state": download["state"],
            "downloaded_bytes": acquired, "total_bytes": total,
            "verified_files": sum(item["state"] == "verified" for item in download["files"]),
            "total_files": len(manifest),
        }
        if index_name:
            directory = root / "indexes" / index_name
            try:
                pipeline = read_json(directory / "pipeline-status.json")
            except (OSError, ValueError):
                pipeline = {}
            status["stage"] = pipeline.get("state", "waiting_download")
            status["indexed_triples"] = pipeline.get("indexed_triples")
            status["run_name"] = Path(pipeline["full_run"]).name if pipeline.get("full_run") else None
            status["pilot_name"] = Path(pipeline["pilot_run"]).name if pipeline.get("pilot_run") else None
            log = directory / "index.log"
            try:
                with log.open("rb") as file:
                    file.seek(0, 2)
                    file.seek(max(0, file.tell() - 64 * 1024))
                    tail = file.read().decode(errors="replace")
                parsed = re.findall(r"Triples parsed: ([0-9,]+)", tail)
                if parsed:
                    status["parsed_triples"] = int(parsed[-1].replace(",", ""))
                lines = [line for line in tail.splitlines() if line.strip()]
                if lines:
                    status["latest_index_message"] = re.sub(r"\x1b\[[0-9;]*m", "", lines[-1])[-180:]
            except OSError:
                pass
            if pipeline.get("error"):
                status["error"] = str(pipeline["error"])[:180]
        result.append(status)
    return result


def make_handler(root: Path, kg_root=KNOWLEDGE_GRAPHS_DIRECTORY):
    class DashboardHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass  # Polling should not fill the terminal.

        def send_content(self, body: bytes, content_type: str, status: int = 200):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; object-src 'none'; frame-ancestors 'none'",
            )
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, data, status: int = 200):
            self.send_content(
                json.dumps(data, ensure_ascii=False).encode(),
                "application/json; charset=utf-8", status,
            )

        def do_GET(self):
            port = self.server.server_port
            if self.headers.get("Host") not in (
                f"127.0.0.1:{port}", f"localhost:{port}"
            ):
                self.send_json({"error": "Local access only"}, 403)
                return
            request = urlsplit(self.path)
            assets = {
                "/": ("index.html", "text/html"),
                "/styles.css": ("styles.css", "text/css"),
                "/app.js": ("app.js", "text/javascript"),
            }
            if request.path in assets:
                filename, content_type = assets[request.path]
                self.send_content(
                    (ASSETS / filename).read_bytes(), content_type + "; charset=utf-8"
                )
                return
            if request.path == "/api/pipelines":
                self.send_json(graph_setup_snapshot(kg_root))
                return
            if request.path == "/api/runs":
                self.send_json(available_runs(root))
                return
            if request.path == "/api/run":
                name = parse_qs(request.query).get("name", [""])[0]
                try:
                    snapshot = run_snapshot(root, name)
                except FileNotFoundError:
                    self.send_json({"error": "Unknown run"}, 404)
                except (OSError, ValueError):
                    self.send_json(
                        {"error": "Run files unavailable; retry shortly"}, 503
                    )
                else:
                    self.send_json(snapshot)
                return
            self.send_json({"error": "Not found"}, 404)

    return DashboardHandler


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs-dir", type=Path, default=RUNS_DIRECTORY)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--kg-root", type=Path, default=KNOWLEDGE_GRAPHS_DIRECTORY)
    args = parser.parse_args(argv)
    root = args.runs_dir.resolve()
    if not root.is_dir():
        parser.error("The runs directory does not exist.")
    if not 1 <= args.port <= 65535:
        parser.error("Port must be between 1 and 65535.")
    with ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(root, args.kg_root.resolve())) as server:
        print(f"PEL dashboard: http://127.0.0.1:{args.port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("Dashboard stopped.", flush=True)


if __name__ == "__main__":
    main()
