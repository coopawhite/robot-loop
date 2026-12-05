"""Telemetry bundles: the files of one attempt, and of each later label, in upload order."""

import json
from dataclasses import dataclass, field, replace

from robot_loop.domain import log, mcap_episode
from robot_loop.domain.model import Episode, Label

SCHEMA_VERSION = 2


@dataclass(frozen=True)
class Telemetry:
    episode: Episode
    images: dict[str, bytes] = field(default_factory=dict)  # name such as "before-cam_a.jpg" to JPEG bytes


def with_images(ep: Episode, images: dict[str, bytes]) -> Telemetry:
    """The attempt's telemetry, its before and after fields naming the first picture of each within the bundle."""
    first = {}
    for name in sorted(images):
        first.setdefault(name.split("-", 1)[0], f"images/{name}")
    return Telemetry(replace(ep, before_image=first.get("before", ""), after_image=first.get("after", "")), images)


def prefix(ep: Episode) -> str:
    return f"raw/{ep.source}/{ep.time[:10]}/{ep.id}/"


def stamp(iso: str) -> str:
    return iso.replace(":", "").replace("+", "Z").replace(".", "")


def files(t: Telemetry) -> list[tuple[str, bytes, str]]:
    """Every file of an attempt's bundle in upload order; the manifest is last because its arrival marks it complete."""
    ep, p = t.episode, prefix(t.episode)
    out = [
        (f"{p}episode.json", log.to_line(ep).encode(), "application/json"),
        (f"{p}episode.mcap", mcap_episode.encode(ep, t.images), "application/octet-stream"),
    ]
    out += [(f"{p}images/{name}", body, "image/jpeg") for name, body in sorted(t.images.items())]
    manifest = {
        "schema_version": SCHEMA_VERSION, "kind": "episode", "episode_id": ep.id, "batch_id": ep.batch_id,
        "source": ep.source, "episode": f"{p}episode.json", "mcap": f"{p}episode.mcap",
        "images": [f"{p}images/{name}" for name in sorted(t.images)],
    }
    out.append((f"{p}manifest.json", json.dumps(manifest).encode(), "application/json"))
    return out


def label_files(ep: Episode, label: Label) -> list[tuple[str, bytes, str]]:
    """A later label's bundle, beside the attempt's own files and never over them."""
    p = f"{prefix(ep)}labels/{stamp(label.labelled_at)}/"
    manifest = {
        "schema_version": SCHEMA_VERSION, "kind": "label", "episode_id": ep.id,
        "source": ep.source, "label": f"{p}label.json",
    }
    return [
        (f"{p}label.json", log.label_to_line(label).encode(), "application/json"),
        (f"{p}manifest.json", json.dumps(manifest).encode(), "application/json"),
    ]


def recording(files: dict[str, bytes]) -> dict[str, bytes]:
    """An attempt's Alloy upload from its bundle's files, named below the bundle; the MCAP is made when the bundle has none."""
    row = files["episode.json"]
    mcap = files.get("episode.mcap")
    if mcap is None:
        images = {
            name.removeprefix("images/"): body
            for name, body in files.items()
            if name.startswith("images/")
        }
        mcap = mcap_episode.encode(log.from_line(row.decode()), images)
    return {"metadata.json": row, "episode.mcap": mcap}
