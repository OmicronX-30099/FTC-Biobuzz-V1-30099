"""Offline server-side example: synthetic request handler wired to Logmoth.

This project is a client-only Android robot controller, so this isolated
server-side example stands in for a server deployment. It preserves the
existing stdlib logging path and adds the opt-in Logmoth exporter. Real traffic
stays disabled unless LOGMOTH_INSTANCE_URL and LOGMOTH_INGEST_KEY are set in
the server environment.
"""
import logging

from logmoth_exporter import LogmothExporter

LOGGER = logging.getLogger("biobuzz.server")
EXPORTER = None


def configure(exporter=None, logger=None):
    global EXPORTER, LOGGER
    if logger is not None:
        LOGGER = logger
    EXPORTER = exporter if exporter is not None else LogmothExporter.from_env()
    return EXPORTER


def handle_request(request_id, status, error=None):
    """Existing logging path plus an allowlisted Logmoth event when enabled."""
    level = "info" if status < 400 else ("warn" if status < 500 else "error")
    LOGGER.log(logging.INFO if level == "info" else logging.WARNING,
               "request %s finished with status %s", request_id, status)
    exporter = EXPORTER if EXPORTER is not None else configure()
    exporter.record(request_id=request_id, level=level, status=status, error=error)


def main():
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s %(message)s")
    exporter = configure()
    # Synthetic requests; filter app_logs by request_id "sample-req-0001".
    handle_request("sample-req-0001", 200)
    handle_request("sample-req-0001", 503, error="upstream_timeout")
    exporter.close()


if __name__ == "__main__":
    main()