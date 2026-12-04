import json

import pytest

from robot_loop.cmd.measurements import SECTIONS, newest


class FakeBucket:
    def __init__(self, docs: dict[str, dict]):
        self.docs = docs

    def keys(self, prefix, name):
        return [k for k in self.docs if k.startswith(prefix) and k.endswith(f"/{name}")]

    def get(self, key):
        return json.dumps(self.docs[key]).encode()


@pytest.mark.parametrize(
    "keys, expected",
    [
        (["measurements/20261205T010000000Z/stack.json"], "20261205T010000000Z"),
        (
            [
                "measurements/20261205T020000000Z/stack.json",
                "measurements/20261205T010000000Z/stack.json",
            ],
            "20261205T020000000Z",
        ),
        (["measurements/photos/20261205T030000000Z-ab.jpg"], None),
    ],
)
def test_newest_picks_the_latest_save_of_each_section(keys, expected):
    out = newest(FakeBucket({k: {"at": k.split("/")[1]} for k in keys}))
    assert set(out) == set(SECTIONS)
    assert (out["stack"] or {}).get("at") == expected
    assert out["blocks"] is None
