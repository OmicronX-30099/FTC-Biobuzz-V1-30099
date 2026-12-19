"""Opt-in server-side Logmoth exporter for isolated server examples.

Offline example: importing this module or creating an exporter does not send
network traffic. The exporter stays disabled unless LOGMOTH_INSTANCE_URL and
LOGMOTH_INGEST_KEY exist in the server environment at runtime. Only allowlisted
attributes leave the process: service, request_id, level, and optional status
or error type. Bodies, headers, raw messages, personal data and secrets are
never exported.
"""
from __future__ import annotations

import http.client
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from collections import deque
from datetime import datetime, timezone
from email.utils import parsedate_to_datetime
from urllib.parse import urlsplit

BATCH_PATH = "/v1/ns/app_logs/events:batch"
MAX_ATTR_BYTES = 256
TRANSIENT_STATUSES = frozenset({408, 425, 429, 500, 502, 503, 504})
NETWORK_ERRORS = (urllib.error.URLError, TimeoutError, OSError, http.client.HTTPException)


class TransportResponse:
    __slots__ = ("status", "headers", "body")

    def __init__(self, status, headers=None, body=b""):
        self.status = int(status)
        self.headers = dict(headers or {})
        self.body = body if isinstance(body, (bytes, bytearray)) else b""


class _NoRedirectHandler(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None  # Reject redirects; never forward the bearer key.


def urllib_transport(method, url, headers, body, timeout):
    """Default HTTPS transport that never follows redirects."""
    request = urllib.request.Request(url, data=body, headers=dict(headers), method=method)
    opener = urllib.request.build_opener(_NoRedirectHandler())
    try:
        with opener.open(request, timeout=timeout) as response:
            return TransportResponse(response.status, response.headers.items(), response.read())
    except urllib.error.HTTPError as error:
        try:
            payload = error.read()
        except Exception:
            payload = b""
        header_items = error.headers.items() if error.headers else {}
        return TransportResponse(error.code, header_items, payload)


def validate_instance_origin(instance_url):
    """Return the normalized HTTPS origin under logmoth.sh or raise ValueError."""
    if not isinstance(instance_url, str):
        raise ValueError("LOGMOTH_INSTANCE_URL must be a string")
    parsed = urlsplit(instance_url.strip())
    if parsed.scheme.lower() != "https":
        raise ValueError("LOGMOTH_INSTANCE_URL must use https")
    if parsed.username is not None or parsed.password is not None or "@" in parsed.netloc:
        raise ValueError("LOGMOTH_INSTANCE_URL must not embed credentials")
    if parsed.query or parsed.fragment:
        raise ValueError("LOGMOTH_INSTANCE_URL must be an origin without query or fragment")
    if parsed.path not in ("", "/"):
        raise ValueError("LOGMOTH_INSTANCE_URL must be an origin without a path")
    host = (parsed.hostname or "").lower()
    if host != "logmoth.sh" and not host.endswith(".logmoth.sh"):
        raise ValueError("LOGMOTH_INSTANCE_URL must be under logmoth.sh")
    labels = host.split(".")
    for label in labels:
        allowed = all(char.isalnum() or char == "-" for char in label)
        if not label or not allowed or label.startswith("-") or label.endswith("-"):
            raise ValueError("LOGMOTH_INSTANCE_URL has an invalid host")
    try:
        port = parsed.port
    except ValueError as error:
        raise ValueError("LOGMOTH_INSTANCE_URL has an invalid port") from error
    origin = "https://" + host
    if port is not None:
        origin += ":" + str(port)
    return origin


def _truncate_utf8(value, limit=MAX_ATTR_BYTES):
    text = str(value)
    data = text.encode("utf-8")
    if len(data) <= limit:
        return text
    return data[:limit].decode("utf-8", "ignore")


def _clean_token(value, limit=64):
    text = str(value).strip()
    for separator in (":", " ", "\t", "\n", "\r"):
        if separator in text:
            text = text.split(separator, 1)[0]
    cleaned = "".join(char for char in text.lower() if char.isalnum() or char in "_.-")
    if not cleaned:
        raise ValueError("attribute token must not be empty")
    return _truncate_utf8(cleaned, limit)


def _rfc3339_now():
    stamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
    return stamp.replace("+00:00", "Z")


def _header_value(headers, name):
    if not headers:
        return None
    entries = headers.items() if hasattr(headers, "items") else headers
    for key, value in entries:
        if str(key).lower() == name:
            return str(value).strip()
    return None


def _retry_after_seconds(headers):
    raw = _header_value(headers, "retry-after")
    if not raw:
        return None
    try:
        return max(0.0, float(raw))
    except ValueError:
        pass
    try:
        when = parsedate_to_datetime(raw)
    except (TypeError, ValueError):
        return None
    if when.tzinfo is None:
        when = when.replace(tzinfo=timezone.utc)
    return max(0.0, (when - datetime.now(timezone.utc)).total_seconds())


def _reply_is_complete(body, expected):
    if not isinstance(body, (bytes, bytearray)):
        return False
    try:
        payload = json.loads(bytes(body).decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        return False
    if not isinstance(payload, dict):
        return False
    accepted = payload.get("accepted")
    events = payload.get("events")
    if isinstance(accepted, bool) or not isinstance(accepted, int):
        return False
    if not isinstance(events, list):
        return False
    return accepted == expected and len(events) == expected


def _stderr_drop(reason, count):
    try:
        sys.stderr.write("logmoth: dropped %d event(s) (%s)\n" % (count, reason))
        sys.stderr.flush()
    except Exception:
        pass


class LogmothExporter:
    """Bounded, batched, off-path exporter. Stays disabled without both config values."""

    def __init__(self, instance_url=None, ingest_key=None, *, service="app",
                 transport=None, max_queue=256, max_batch_size=20,
                 flush_interval=2.0, request_timeout=5.0, max_retries=3,
                 base_backoff=0.5, max_backoff=8.0, sleep=time.sleep, on_drop=None):
        self.enabled = False
        if not instance_url or not ingest_key:
            return
        self._origin = validate_instance_origin(instance_url)
        self._endpoint = self._origin + BATCH_PATH
        self._ingest_key = str(ingest_key)
        self._service = _clean_token(service, 64)
        self._transport = transport or urllib_transport
        self._max_queue = max(1, int(max_queue))
        self._max_batch_size = max(1, int(max_batch_size))
        self._flush_interval = max(0.0, float(flush_interval))
        self._request_timeout = max(0.1, float(request_timeout))
        self._max_retries = max(0, int(max_retries))
        self._base_backoff = max(0.0, float(base_backoff))
        self._max_backoff = max(self._base_backoff, float(max_backoff))
        self._sleep = sleep
        self._on_drop = on_drop or _stderr_drop
        self._queue = deque()
        self._cond = threading.Condition()
        self._closing = False
        self._worker = threading.Thread(target=self._run, name="logmoth-exporter", daemon=True)
        self._worker.start()
        self.enabled = True

    @classmethod
    def from_env(cls, env=None, **kwargs):
        """Build from runtime environment variables; disabled when either is missing."""
        values = os.environ if env is None else env
        instance_url = (values.get("LOGMOTH_INSTANCE_URL") or "").strip()
        ingest_key = (values.get("LOGMOTH_INGEST_KEY") or "").strip()
        if not instance_url or not ingest_key:
            return cls(None, None, **kwargs)
        try:
            return cls(instance_url, ingest_key, **kwargs)
        except ValueError:
            return cls(None, None, **kwargs)

    def record(self, *, request_id, level="info", status=None, error=None):
        """Queue one allowlisted event without network I/O on the calling path."""
        if not self.enabled:
            return False
        event = self._build_event(request_id=request_id, level=level, status=status, error=error)
        dropped = 0
        with self._cond:
            if self._closing:
                return False
            while len(self._queue) >= self._max_queue:
                self._queue.popleft()
                dropped += 1
            self._queue.append(event)
            self._cond.notify_all()
        if dropped:
            self._surface_drop("queue_full", dropped)
        return True

    def close(self, timeout=30.0):
        """Flush queued events and stop the worker thread."""
        if not self.enabled:
            return True
        with self._cond:
            self._closing = True
            self._cond.notify_all()
        self._worker.join(timeout)
        return not self._worker.is_alive()

    def _build_event(self, *, request_id, level, status, error):
        request_token = _truncate_utf8(str(request_id).strip())
        if not request_token:
            raise ValueError("request_id must not be empty")
        attrs = {
            "service": self._service,
            "request_id": request_token,
            "level": _clean_token(level, 32),
        }
        if status is not None:
            if isinstance(status, bool):
                raise ValueError("status must be an integer")
            attrs["status"] = int(status)
        if error is not None:
            error_type = type(error).__name__ if isinstance(error, BaseException) else error
            attrs["error"] = _clean_token(error_type, 64)
        return {
            "ts": _rfc3339_now(),
            "idempotency_key": uuid.uuid4().hex,
            "attrs": attrs,
        }

    def _surface_drop(self, reason, count):
        try:
            self._on_drop(reason, count)
        except Exception:
            pass

    def _encode_batch(self, batch):
        lines = [json.dumps(event, separators=(",", ":"), ensure_ascii=False) for event in batch]
        return ("\n".join(lines) + "\n").encode("utf-8")

    def _headers(self):
        return {
            "Authorization": "Bearer " + self._ingest_key,
            "Content-Type": "application/x-ndjson",
        }

    def _backoff(self, attempt, retry_after):
        delay = self._base_backoff * (2 ** attempt)
        if retry_after is not None:
            delay = max(delay, retry_after)
        return min(self._max_backoff, max(0.0, delay))

    def _run(self):
        while True:
            with self._cond:
                while not self._queue and not self._closing:
                    self._cond.wait()
                if not self._queue and self._closing:
                    return
                deadline = time.monotonic() + self._flush_interval
                while not self._closing and len(self._queue) < self._max_batch_size:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    self._cond.wait(remaining)
                size = min(len(self._queue), self._max_batch_size)
                batch = [self._queue.popleft() for _ in range(size)]
            self._send_batch(batch)

    def _send_batch(self, batch):
        body = self._encode_batch(batch)
        headers = self._headers()
        attempt = 0
        while True:
            try:
                response = self._transport("POST", self._endpoint, dict(headers), body, self._request_timeout)
            except NETWORK_ERRORS:
                if attempt < self._max_retries:
                    self._sleep(self._backoff(attempt, None))
                    attempt += 1
                    continue
                self._surface_drop("network_error", len(batch))
                return
            except Exception:
                self._surface_drop("transport_error", len(batch))
                return
            status = int(getattr(response, "status", 0))
            if status == 200:
                if _reply_is_complete(getattr(response, "body", b""), len(batch)):
                    return
                self._surface_drop("invalid_reply", len(batch))
                return
            if status in TRANSIENT_STATUSES and attempt < self._max_retries:
                retry_after = _retry_after_seconds(getattr(response, "headers", None))
                self._sleep(self._backoff(attempt, retry_after))
                attempt += 1
                continue
            self._surface_drop("http_%d" % status, len(batch))
            return