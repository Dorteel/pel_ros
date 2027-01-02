"""Bounded acquisition retries and observable request timing."""

import base64
import json
import time
from datetime import datetime, timedelta, timezone
from email.utils import parsedate_to_datetime

from algorithm.query_client import LiveRecordingClient, QueryFailure


class RetryingLiveRecordingClient(LiveRecordingClient):
    """Retry transient failures; never retry a known partial or invalid query."""

    def __init__(
        self, directory, user_agent: str, interval_seconds: float = 60,
        timeout_seconds: float = 30, max_attempts: int = 3,
        retry_delay_seconds: float = 2,
    ):
        super().__init__(directory, user_agent, interval_seconds, timeout_seconds)
        if not 1 <= max_attempts <= 3 or retry_delay_seconds < 2:
            raise ValueError("Use one to three attempts and at least two seconds retry delay.")
        self.max_attempts = max_attempts
        self.retry_delay_seconds = retry_delay_seconds
        self.base_interval_seconds = interval_seconds
        self.endpoint_cooldowns = {}
        self.cooldowns_loaded = False

    def _load_cooldowns(self):
        if self.cooldowns_loaded:
            return
        path = self.store.directory / "cooldown.json"
        if path.is_file():
            self.endpoint_cooldowns = json.loads(path.read_text(encoding="utf-8"))
        self.cooldowns_loaded = True

    def _increase_cooldown(self, endpoint, delay):
        previous = self.endpoint_cooldowns.get(endpoint, {}).get(
            "interval_seconds", self.base_interval_seconds
        )
        # Retry-After is a one-time server-mandated pause. Increase the
        # subsequent request spacing independently to avoid hammering the service.
        interval = max(previous * 2, 2.0, self.base_interval_seconds)
        self.endpoint_cooldowns[endpoint] = {
            "interval_seconds": interval,
            "not_before": (datetime.now(timezone.utc) + timedelta(seconds=delay)).isoformat(),
            "policy_version": 2,
        }
        temporary = self.store.directory / "cooldown.json.tmp"
        temporary.write_text(json.dumps(self.endpoint_cooldowns, indent=2), encoding="utf-8")
        temporary.replace(self.store.directory / "cooldown.json")
        print(f"Endpoint cooldown increased to {interval}s: {endpoint}", flush=True)

    def _wait_for_endpoint(self, endpoint):
        cooldown = self.endpoint_cooldowns.get(endpoint, {})
        self.interval_seconds = max(
            self.base_interval_seconds, cooldown.get("interval_seconds", 0)
        )
        if cooldown.get("not_before"):
            remaining = (
                datetime.fromisoformat(cooldown["not_before"]) - datetime.now(timezone.utc)
            ).total_seconds()
            if remaining > 0:
                print(f"Waiting for endpoint cooldown until {cooldown['not_before']}.", flush=True)
                time.sleep(remaining)

    def _retry_delay(self, endpoint, record, attempt: int):
        status = record["status"]
        delay = self.retry_delay_seconds * (2 ** (attempt - 1))
        if status in (None, 502, 504):
            return delay
        if status == 500:
            body = base64.b64decode(record["body_base64"]).decode(errors="replace").lower()
            if any(marker in body for marker in (
                "timeoutexception", "sr549", "syntax error", "parse error", "malformed",
            )):
                return None
            return delay
        if status in (429, 503):
            after = record.get("response_headers", {}).get("retry-after")
            if not after and status == 429:
                # Conservative cooldown when the server does not specify Retry-After.
                delay = max(60, delay)
            if after:
                try:
                    if after.isdigit():
                        required_wait = int(after)
                    else:
                        date = parsedate_to_datetime(after)
                        required_wait = (date - datetime.now(timezone.utc)).total_seconds()
                    delay = max(delay, required_wait)
                except (ValueError, TypeError):
                    return None
            else:
                delay = max(5, delay)
            self._increase_cooldown(endpoint, delay)
            return delay
        return None

    def _save_timing(self, endpoint, query, record, attempt, started, request_started):
        finished = time.monotonic()
        entry = {
            "query_record": self.store.path(endpoint, query).name,
            "endpoint": endpoint,
            "attempt": attempt,
            "status": record["status"],
            "retrieved_at": record["retrieved_at"],
            "wait_seconds": round(max(0, request_started - started), 3),
            "request_seconds": round(max(0, finished - request_started), 3),
            "interval_seconds": self.interval_seconds,
        }
        with (self.store.directory / "timings.jsonl").open("a", encoding="utf-8") as file:
            file.write(json.dumps(entry) + "\n")

    def _archive_attempt(self, path, attempt: int):
        archive = self.store.directory / "attempts"
        archive.mkdir(exist_ok=True)
        destination = archive / f"{path.stem}.attempt-{attempt}.json"
        # Preserve the exact failed response before removing its canonical slot.
        with destination.open("xb") as file:
            file.write(path.read_bytes())
        path.unlink()

    def execute(self, endpoint: str, query: str) -> dict:
        try:
            return self._execute_with_retries(endpoint, query)
        except QueryFailure as error:
            path = self.store.path(endpoint, query)
            error.query_record = path.name if path.is_file() else None
            error.query_error = self._describe_failure(error, path)
            raise

    def _describe_failure(self, error, path):
        if not path.is_file():
            return {
                "type": "endpoint_cooldown" if "cooling down" in str(error) else "unrecorded_query_failure",
                "http_status": None,
                "detail": str(error),
            }
        record = json.loads(path.read_text(encoding="utf-8"))
        status = record["status"]
        headers = record.get("response_headers", {})
        body = base64.b64decode(record["body_base64"]).decode(errors="replace")
        lower = body.lower()
        if status is None:
            kind = "network_failure"
        elif status == 429:
            kind = "rate_limit"
        elif "sr549" in lower:
            kind = "virtuoso_sr549"
        elif "timeoutexception" in lower:
            kind = "endpoint_timeout"
        elif status == 206 or "x-sparql-maxrows" in headers or headers.get("x-sql-state") == "S1TAT":
            kind = "partial_response"
        elif status == 200:
            kind = "invalid_response"
        else:
            kind = f"http_{status}"
        return {
            "type": kind,
            "http_status": status,
            "sql_state": headers.get("x-sql-state"),
            "detail": (body[:500] if status != 200 else str(error)),
        }

    def _execute_with_retries(self, endpoint: str, query: str) -> dict:
        path = self.store.path(endpoint, query)
        if path.is_file():
            return super().execute(endpoint, query)

        self._load_cooldowns()
        for attempt in range(1, self.max_attempts + 1):
            started = time.monotonic()
            self._wait_for_endpoint(endpoint)
            try:
                result = super().execute(endpoint, query)
            except QueryFailure:
                if not path.is_file():
                    raise
                record = json.loads(path.read_text(encoding="utf-8"))
                self._save_timing(endpoint, query, record, attempt, started, self.last_request[endpoint])
                delay = self._retry_delay(endpoint, record, attempt)
                if attempt == self.max_attempts or delay is None:
                    raise
                self._archive_attempt(path, attempt)
                print(f"Transient query failure ({record['status']}); retrying in {delay}s.", flush=True)
                if record["status"] not in (429, 503):
                    time.sleep(delay)
                # Throttle cooldown is enforced before the next request instead.
            else:
                record = json.loads(path.read_text(encoding="utf-8"))
                self._save_timing(endpoint, query, record, attempt, started, self.last_request[endpoint])
                return result
