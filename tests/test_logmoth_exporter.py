"""Offline tests for the Logmoth exporter with an in-memory fake transport.

Run from the repository root with the built-in runner:
    python -m unittest discover -s tests -p "test_logmoth*.py" -v

The test uses synthetic inputs only. No network, credentials or app
dependencies are used. After a real server run, filter app_logs by the sample
request_id "req-sample-123" and inspect the service attribute.
"""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import logmoth_exporter as logmoth


class FakeTransport:
    def __init__(self, replies):
        self.replies = list(replies)
        self.calls = []

    def __call__(self, method, url, headers, body, timeout):
        self.calls.append({
            "method": method,
            "url": url,
            "headers": dict(headers),
            "body": body,
            "timeout": timeout,
        })
        if not self.replies:
            raise AssertionError("unexpected extra request")
        status, reply_headers, reply_body = self.replies.pop(0)
        if isinstance(reply_body, (dict, list)):
            reply_body = json.dumps(reply_body).encode("utf-8")
        return logmoth.TransportResponse(status, reply_headers, reply_body)


def ok_reply(count):
    events = [{"status": "accepted"} for _ in range(count - 1)] + [{"status": "duplicate"}]
    return (200, {"Content-Type": "application/json"}, {"accepted": count, "events": events})


def make_exporter(transport, **kwargs):
    options = {
        "service": "biobuzz-server",
        "transport": transport,
        "max_batch_size": 10,
        "flush_interval": 60.0,
        "sleep": lambda seconds: None,
    }
    options.update(kwargs)
    return logmoth.LogmothExporter("https://demo.logmoth.sh", "test-ingest-key-not-real", **options)


class LogmothExporterTests(unittest.TestCase):
    def test_retries_rate_limit_with_identical_bytes_and_allowlisted_attrs(self):
        transport = FakeTransport([
            (429, {"Retry-After": "2"}, {"error": "rate_limited"}),
            ok_reply(2),
        ])
        sleeps = []
        dropped = []
        exporter = make_exporter(
            transport,
            sleep=sleeps.append,
            on_drop=lambda reason, count: dropped.append((reason, count)),
        )
        self.assertTrue(exporter.enabled)
        self.assertTrue(exporter.record(request_id="req-sample-123", level="info", status=200))
        self.assertTrue(exporter.record(request_id="req-sample-123", level="error",
                                       status=503, error="UpstreamTimeout: body=secret"))
        self.assertEqual(transport.calls, [])
        exporter.close()

        self.assertEqual(dropped, [])
        self.assertEqual(len(transport.calls), 2)
        first, second = transport.calls
        for call in transport.calls:
            self.assertEqual(call["method"], "POST")
            self.assertEqual(call["url"], "https://demo.logmoth.sh/v1/ns/app_logs/events:batch")
            self.assertEqual(call["headers"]["Authorization"], "Bearer test-ingest-key-not-real")
            self.assertEqual(call["headers"]["Content-Type"], "application/x-ndjson")
            self.assertGreater(call["timeout"], 0)
        self.assertEqual(first["body"], second["body"])
        self.assertEqual(sleeps, [2.0])

        lines = [json.loads(line) for line in second["body"].decode("utf-8").splitlines()]
        self.assertEqual(len(lines), 2)
        allowed = {"service", "request_id", "level", "status", "error"}
        for line in lines:
            self.assertTrue(line["ts"].endswith("Z"))
            self.assertTrue({"service", "request_id", "level", "status"} <= set(line["attrs"]))
            self.assertLessEqual(set(line["attrs"]), allowed)
            self.assertEqual(line["attrs"]["request_id"], "req-sample-123")
            self.assertEqual(line["attrs"]["service"], "biobuzz-server")
            for forbidden in ("body", "headers", "message", "secret", "password", "auth"):
                self.assertNotIn(forbidden, line["attrs"])
        self.assertEqual(lines[0]["attrs"]["status"], 200)
        self.assertEqual(lines[1]["attrs"]["level"], "error")
        self.assertEqual(lines[1]["attrs"]["error"], "upstreamtimeout")
        self.assertNotIn(b"secret", second["body"])
        keys = [line["idempotency_key"] for line in lines]
        self.assertEqual(len(set(keys)), 2)
        self.assertTrue(all(keys))

    def test_missing_configuration_sends_nothing(self):
        transport = FakeTransport([])
        exporter = logmoth.LogmothExporter.from_env(env={}, transport=transport, flush_interval=0.0)
        self.assertFalse(exporter.enabled)
        self.assertFalse(exporter.record(request_id="req-offline", level="info", status=200))
        self.assertTrue(exporter.close())
        self.assertEqual(transport.calls, [])

        partial = {"LOGMOTH_INSTANCE_URL": "https://demo.logmoth.sh"}
        exporter = logmoth.LogmothExporter.from_env(env=partial, transport=transport, flush_interval=0.0)
        self.assertFalse(exporter.enabled)
        exporter.record(request_id="req-offline", level="info", status=200)
        exporter.close()
        self.assertEqual(transport.calls, [])

    def test_rejects_bad_origins_redirects_and_partial_replies(self):
        self.assertEqual(logmoth.validate_instance_origin("https://demo.logmoth.sh"),
                         "https://demo.logmoth.sh")
        for bad in (
            "http://demo.logmoth.sh",
            "https://logmoth.com",
            "https://demo.logmoth.sh.evil.example",
            "https://user:pass@demo.logmoth.sh",
            "https://demo.logmoth.sh/path",
            "https://demo.logmoth.sh?x=1",
        ):
            with self.assertRaises(ValueError):
                logmoth.validate_instance_origin(bad)

        dropped = []
        redirect_transport = FakeTransport([(302, {"Location": "https://elsewhere.example/"}, b"")])
        exporter = make_exporter(redirect_transport,
                                 on_drop=lambda reason, count: dropped.append((reason, count)))
        exporter.record(request_id="req-redirect", level="warn", status=302)
        exporter.close()
        self.assertEqual(len(redirect_transport.calls), 1)
        self.assertEqual(dropped, [("http_302", 1)])

        dropped = []
        partial_transport = FakeTransport([
            (200, {"Content-Type": "application/json"}, {"accepted": 1, "events": [{}]}),
        ])
        exporter = make_exporter(partial_transport,
                                 on_drop=lambda reason, count: dropped.append((reason, count)))
        exporter.record(request_id="req-partial", level="warn", status=200)
        exporter.record(request_id="req-partial", level="warn", status=200)
        exporter.close()
        self.assertEqual(len(partial_transport.calls), 1)
        self.assertEqual(dropped, [("invalid_reply", 2)])


if __name__ == "__main__":
    unittest.main()