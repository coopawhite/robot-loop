"""Reads attempt and label bundles under raw/<source>/<date>/<id>/ from any store with keys and get.

The stand-in for the Iceberg tables: it has attempts and labels but no model reviews.
"""

import json
import sys
from collections import Counter

from robot_loop.domain import labels, log
from robot_loop.domain.model import TASKS, Episode, Review


class BundleReader:
    def __init__(self, store, all_sources=("robot", "sim", "fake"), say=lambda line: print(line, file=sys.stderr)):
        self.store, self.all_sources, self.say = store, all_sources, say

    def episodes(self, since=None, sources=(), episode_id=None) -> list[Episode]:
        sources = sources or self.all_sources
        wanted = [
            (name, key)
            for source in sources
            for name in ("episode.json", "label.json")
            for key in self.store.keys(f"raw/{source}/", name)
            if not (since and key.split("/")[2] < since[:10]) and not (episode_id and key.split("/")[3] != episode_id)
        ]
        attempts = sum(name == "episode.json" for name, _ in wanted)
        self.say(f"reading {attempts} attempts and {len(wanted) - attempts} labels from {', '.join(sources)}")
        found, labelled, skipped = {}, [], Counter()
        for name, key in wanted:
            line = self.store.get(key).decode()
            if name == "label.json":
                labelled.append(log.label_from_line(line))
            elif (task := json.loads(line).get("task", "place")) not in TASKS:
                skipped[task] += 1
            else:
                found[key.split("/")[3]] = log.from_line(line)
        for task, n in skipped.items():
            self.say(f"skipped {n} bundles with task {task}")
        newest = labels.newest([labels.first_label(e) for e in found.values()] + labelled)
        return [labels.apply(e, newest.get(e.id)) for e in found.values() if not since or e.time >= since]

    def reviews(self, since=None) -> list[Review]:
        return []
