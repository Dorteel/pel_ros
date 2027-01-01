"""Exact query-response recordings; replay does not have a network fallback."""

import base64
import hashlib
import json
import time
from datetime import datetime, timezone
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen


class QueryFailure(RuntimeError):
    """A missing recording, failed request or invalid response, not a miss."""


class QueryStore:
    def __init__(self, directory):
        self.directory = Path(directory)

    def path(self, endpoint: str, query: str) -> Path:
        identity = json.dumps([endpoint, query], ensure_ascii=False)
        key = hashlib.sha256(identity.encode("utf-8")).hexdigest()
        return self.directory / (key + ".json")

    def read(self, endpoint: str, query: str) -> dict:
        path = self.path(endpoint, query)
        if not path.is_file():
            raise QueryFailure("No recording for query: " + path.name)
        record = json.loads(path.read_text(encoding="utf-8"))
        if record["endpoint"] != endpoint or record["query"] != query:
            raise QueryFailure("Recording query identity does not match.")
        body = base64.b64decode(record["body_base64"], validate=True)
        if hashlib.sha256(body).hexdigest() != record["body_sha256"]:
            raise QueryFailure("Recorded response digest does not match.")
        if record["status"] != 200:
            raise QueryFailure(f"Recorded request failed: {record['status']}")
        try:
            result = json.loads(body)
            if not isinstance(result["results"]["bindings"], list):
                raise TypeError("bindings is not a list")
        except (ValueError, KeyError, TypeError) as error:
            raise QueryFailure("Invalid SPARQL JSON response.") from error
        return result

    def write(self, endpoint: str, query: str, status, body: bytes):
        self.directory.mkdir(parents=True, exist_ok=True)
        record = {
            "endpoint": endpoint,
            "query": query,
            "retrieved_at": datetime.now(timezone.utc).isoformat(),
            "status": status,
            "body_sha256": hashlib.sha256(body).hexdigest(),
            "body_base64": base64.b64encode(body).decode("ascii"),
        }
        # Never overwrite an earlier observation, including a failed one.
        with self.path(endpoint, query).open("x", encoding="utf-8") as file:
            json.dump(record, file, indent=2)


class ReplayClient:
    def __init__(self, directory):
        self.store = QueryStore(directory)

    def execute(self, endpoint: str, query: str) -> dict:
        return self.store.read(endpoint, query)


class LiveRecordingClient:
    def __init__(
        self,
        directory,
        user_agent: str,
        interval_seconds: float = 60.0,
        timeout_seconds: float = 30.0,
    ):
        self.store = QueryStore(directory)
        self.user_agent = user_agent
        if not user_agent.strip() or interval_seconds < 0 or timeout_seconds <= 0:
            raise ValueError("Supply a user agent and valid request timing.")
        self.interval_seconds = interval_seconds
        self.timeout_seconds = timeout_seconds
        self.last_request = {}

    def execute(self, endpoint: str, query: str) -> dict:
        # Reuse a response within this recording run for fair comparisons.
        if self.store.path(endpoint, query).is_file():
            return self.store.read(endpoint, query)

        previous_request_time = self.last_request.get(endpoint)
        if previous_request_time is not None:
            elapsed = time.monotonic() - previous_request_time
            wait_seconds = self.interval_seconds - elapsed
            if wait_seconds > 0:
                time.sleep(wait_seconds)
        self.last_request[endpoint] = time.monotonic()

        # GET matches the historical client; the run chooses its graph endpoint.
        separator = "&" if "?" in endpoint else "?"
        url = endpoint + separator + urlencode({"query": query})
        request = Request(
            url,
            headers={
                "Accept": "application/sparql-results+json",
                "User-Agent": self.user_agent,
            },
        )

        try:
            with urlopen(request, timeout=self.timeout_seconds) as response:
                self.store.write(
                    endpoint, query, response.status, response.read()
                )
        except HTTPError as error:
            self.store.write(endpoint, query, error.code, error.read())
            # No retry loop: an outage or throttling makes acquisition incomplete.
            retry_after = error.headers.get("Retry-After")
            raise QueryFailure(
                f"HTTP {error.code}; Retry-After: {retry_after}"
            ) from error
        except (URLError, TimeoutError) as error:
            self.store.write(endpoint, query, None, str(error).encode("utf-8"))
            raise QueryFailure("Network request failed.") from error

        return self.store.read(endpoint, query)
