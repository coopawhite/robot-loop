"""Publishing bundles to a sink, each manifest last because its arrival marks the bundle complete."""

import logging

from robot_loop.domain.bundle import Telemetry, files, label_files
from robot_loop.domain.model import Episode, Label
from robot_loop.ports import TelemetrySink

log = logging.getLogger(__name__)


def publish(sink: TelemetrySink, bundle: list[tuple[str, bytes, str]]) -> str:
    for key, body, content_type in bundle:
        sink.put(key, body, content_type)
    return bundle[-1][0].rsplit("/", 1)[0] + "/"


def publish_telemetry(sink: TelemetrySink, t: Telemetry) -> str:
    return publish(sink, files(t))


def publish_label(sink: TelemetrySink, ep: Episode, label: Label) -> str:
    return publish(sink, label_files(ep, label))


class Fanout:
    """Delivers each whole bundle to the first sink, which must succeed, and then to the rest, whose failures are logged."""

    def __init__(self, sinks):
        self.sinks = tuple(sinks)
        self.primary = self.sinks[0]
        self._pending = []

    def put(self, key, body, content_type):
        self._pending.append((key, body, content_type))
        if not key.endswith("/manifest.json"):
            return
        bundle = self._pending
        self._pending = []
        for sink in self.sinks:
            try:
                for item in bundle:
                    sink.put(*item)
            except Exception as e:
                if sink is self.primary:
                    raise
                log.warning("%s failed for %s: %r", type(sink).__name__, key, e)


def publish_or_keep(
    t: Telemetry, remote: TelemetrySink | None, local: TelemetrySink, say
) -> str:
    """Publishes to the remote sink, or to the local one when there is none or the upload fails."""
    if remote is not None:
        try:
            return publish_telemetry(remote, t)
        except Exception as e:  # noqa: BLE001 - any upload failure falls back to the local sink
            name = type(getattr(remote, "primary", remote)).__name__
            say(f"  {name} upload failed ({type(e).__name__}); saved locally instead")
    return publish_telemetry(local, t)
