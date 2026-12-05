"""Publishing bundles to a sink, each manifest last because its arrival marks the bundle complete."""

import logging
import queue
import threading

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


class Behind:
    """A sink that publishes each whole bundle on a background thread, in order, to `remote`, or to `fallback` when
    that fails, so an attempt never waits on an upload; close() waits for every queued bundle."""

    def __init__(self, remote: TelemetrySink, fallback: TelemetrySink, say=print):
        self.remote, self.fallback, self.say = remote, fallback, say
        self._pending = []
        self._queue = queue.Queue()
        self._thread = threading.Thread(target=self._work, daemon=True)
        self._thread.start()

    def put(self, key, body, content_type):
        self._pending.append((key, body, content_type))
        if key.endswith("/manifest.json"):
            self._queue.put(self._pending)
            self._pending = []

    def close(self) -> None:
        self._queue.put(None)
        self._thread.join()

    def _work(self):
        while (bundle := self._queue.get()) is not None:
            try:
                publish(self.remote, bundle)
            except Exception as e:  # noqa: BLE001 - any upload failure falls back to the local sink
                name = type(getattr(self.remote, "primary", self.remote)).__name__
                self.say(f"  {name} upload failed ({type(e).__name__}); saved locally instead")
                try:
                    publish(self.fallback, bundle)
                except Exception as e:  # noqa: BLE001 - a failed save must not stop the next bundle
                    log.warning("Could not save %s: %r", bundle[-1][0], e)


def publish_or_keep(
    t: Telemetry, remote: TelemetrySink | None, local: TelemetrySink, say
) -> str:
    """Publishes to the remote sink, or to the local one when there is none or the upload fails, and never raises:
    when the local save fails too it says so and returns ''."""
    if remote is not None:
        try:
            return publish_telemetry(remote, t)
        except Exception as e:  # noqa: BLE001 - any upload failure falls back to the local sink
            name = type(getattr(remote, "primary", remote)).__name__
            say(f"  {name} upload failed ({type(e).__name__}); saved locally instead")
    try:
        return publish_telemetry(local, t)
    except Exception as e:
        log.exception("Could not save episode %s", t.episode.id)
        say(f"  Could not save episode {t.episode.id} ({type(e).__name__}: {e}); its row is kept")
        return ""
