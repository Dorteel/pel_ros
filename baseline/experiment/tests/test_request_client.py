"""Transient retry, preservation, and failure classification without network."""

import json
import tempfile
import unittest
from pathlib import Path
from urllib.error import URLError, HTTPError
from io import BytesIO
from unittest.mock import MagicMock, patch

from algorithm.query_client import QueryFailure
from experiment.request_client import RetryingLiveRecordingClient


class RetryTest(unittest.TestCase):
    def test_retry_success_archives_failed_attempt_and_records_timing(self):
        with tempfile.TemporaryDirectory() as temporary:
            client = RetryingLiveRecordingClient(temporary, "fixture", interval_seconds=0)
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.headers = {}
            response.read.return_value = b'{"results":{"bindings":[]}}'
            with patch("experiment.request_client.time.sleep"), patch(
                "algorithm.query_client.urlopen", side_effect=[URLError("temporary"), response]
            ) as urlopen:
                result = client.execute("https://example.invalid/sparql", "query")
            self.assertEqual(result["results"]["bindings"], [])
            self.assertEqual(urlopen.call_count, 2)
            attempts = list((Path(temporary) / "attempts").glob("*.json"))
            self.assertEqual(len(attempts), 1)
            self.assertIsNone(json.loads(attempts[0].read_text())["status"])
            timings = [json.loads(row) for row in (Path(temporary)/"timings.jsonl").read_text().splitlines()]
            self.assertEqual([row["attempt"] for row in timings], [1, 2])

    def test_deterministic_virtuoso_error_not_retried(self):
        with tempfile.TemporaryDirectory() as temporary:
            client = RetryingLiveRecordingClient(temporary, "fixture", interval_seconds=0)
            error = HTTPError("https://example.invalid", 500, "Internal error", {}, BytesIO(b"Virtuoso SR549"))
            with patch("algorithm.query_client.urlopen", side_effect=error) as urlopen:
                with self.assertRaises(QueryFailure):
                    client.execute("https://example.invalid/sparql", "query")
            self.assertEqual(urlopen.call_count, 1)

    def test_429_without_retry_after_backs_off_one_minute(self):
        with tempfile.TemporaryDirectory() as temporary:
            client = RetryingLiveRecordingClient(temporary, "fixture", interval_seconds=0.5)
            error = HTTPError("https://example.invalid", 429, "Throttled", {}, BytesIO(b"rate limit"))
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.headers = {}
            response.read.return_value = b'{"results":{"bindings":[]}}'
            with patch("experiment.request_client.time.sleep") as sleep, patch(
                "algorithm.query_client.urlopen", side_effect=[error, response]
            ) as urlopen:
                self.assertEqual(client.execute("https://example.invalid/sparql", "query"),
                                 {"results": {"bindings": []}})
            self.assertEqual(urlopen.call_count, 2)
            self.assertGreaterEqual(max(call.args[0] for call in sleep.call_args_list), 59)
            cooldown = json.loads((Path(temporary) / "cooldown.json").read_text())
            self.assertEqual(cooldown["https://example.invalid/sparql"]["interval_seconds"], 2.0)

    def test_retry_after_increases_only_affected_endpoint(self):
        with tempfile.TemporaryDirectory() as temporary:
            client = RetryingLiveRecordingClient(temporary, "fixture", interval_seconds=0.5)
            error = HTTPError("https://a.invalid", 429, "Throttled", {"Retry-After": "3"}, BytesIO(b"rate limit"))
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.headers = {}
            response.read.return_value = b'{"results":{"bindings":[]}}'
            with patch("experiment.request_client.time.sleep"), patch(
                "algorithm.query_client.urlopen", side_effect=[error, response, response]
            ):
                client.execute("https://a.invalid/sparql", "query")
                client.execute("https://b.invalid/sparql", "query")
            self.assertEqual(client.endpoint_cooldowns["https://a.invalid/sparql"]["interval_seconds"], 2.0)
            self.assertNotIn("https://b.invalid/sparql", client.endpoint_cooldowns)
            self.assertEqual(client.interval_seconds, 0.5)

    def test_long_retry_after_pauses_then_retries_same_query(self):
        with tempfile.TemporaryDirectory() as temporary:
            client = RetryingLiveRecordingClient(temporary, "fixture", interval_seconds=0.5)
            error = HTTPError("https://a.invalid", 429, "Throttled", {"Retry-After": "120"}, BytesIO(b"rate limit"))
            response = MagicMock()
            response.__enter__.return_value = response
            response.status = 200
            response.headers = {}
            response.read.return_value = b'{"results":{"bindings":[]}}'
            with patch("experiment.request_client.time.sleep") as sleep, patch(
                "algorithm.query_client.urlopen", side_effect=[error, response]
            ) as urlopen:
                client.execute("https://a.invalid/sparql", "query")
                self.assertEqual(urlopen.call_count, 2)
                self.assertGreaterEqual(max(call.args[0] for call in sleep.call_args_list), 119)
                self.assertEqual(client.endpoint_cooldowns["https://a.invalid/sparql"]["interval_seconds"], 2.0)
