"""Reads attempt and label bundles under raw/<source>/<date>/<id>/ from any store with keys and get.

The stand-in for the Iceberg tables: it has attempts and labels but no model reviews.
"""

from robot_loop.domain import labels, log
from robot_loop.domain.model import Episode, Review


class BundleReader:
    def __init__(self, store, all_sources=("robot", "sim", "fake")):
        self.store, self.all_sources = store, all_sources

    def episodes(self, since=None, sources=(), episode_id=None) -> list[Episode]:
        found, labelled = {}, []
        for source in sources or self.all_sources:
            for name in ("episode.json", "label.json"):
                for key in self.store.keys(f"raw/{source}/", name):
                    date, eid = key.split("/")[2:4]
                    if (since and date < since[:10]) or (episode_id and eid != episode_id):
                        continue
                    line = self.store.get(key).decode()
                    if name == "episode.json":
                        found[eid] = log.from_line(line)
                    else:
                        labelled.append(log.label_from_line(line))
        newest = labels.newest([labels.first_label(e) for e in found.values()] + labelled)
        return [labels.apply(e, newest.get(e.id)) for e in found.values() if not since or e.time >= since]

    def reviews(self, since=None) -> list[Review]:
        return []
