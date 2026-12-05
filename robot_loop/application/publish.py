"""Publishing bundles to a sink, each manifest last because its arrival marks the bundle complete."""

from robot_loop.domain.bundle import Telemetry, files, label_files
from robot_loop.domain.model import Episode, Label
from robot_loop.ports import TelemetrySink


def publish(sink: TelemetrySink, bundle: list[tuple[str, bytes, str]]) -> str:
    for key, body, content_type in bundle:
        sink.put(key, body, content_type)
    return bundle[-1][0].rsplit("/", 1)[0] + "/"


def publish_telemetry(sink: TelemetrySink, t: Telemetry) -> str:
    return publish(sink, files(t))


def publish_label(sink: TelemetrySink, ep: Episode, label: Label) -> str:
    return publish(sink, label_files(ep, label))


class Fanout:
    """Sends each object to every sink, and still tries the rest when one fails."""

    def __init__(self, sinks):
        self.sinks = tuple(sinks)

    def put(self, key, body, content_type):
        errors = []
        for sink in self.sinks:
            try:
                sink.put(key, body, content_type)
            except Exception as e:  # noqa: BLE001 - one sink must not block the others
                errors.append(e)
        if errors:
            raise errors[0]


def publish_or_keep(
    t: Telemetry, remote: TelemetrySink | None, local: TelemetrySink, say
) -> str:
    """Publishes to the remote sink, or to the local one when there is none or the upload fails."""
    if remote is not None:
        try:
            return publish_telemetry(remote, t)
        except Exception as e:  # noqa: BLE001 - any upload failure falls back to the local sink
            say(f"  upload failed ({type(e).__name__}); saved locally instead")
    return publish_telemetry(local, t)
