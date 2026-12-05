"""Run the fixed research cases through the vendor controller bound only to loopback."""

import json
import random

from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import World
from robot_loop.domain.moves import CUP_OFF
from sim.reset_study import cases, run_case, settings, summarize


def main():
    from fake_robot import serve

    tower, policy, limits = settings("calibration/fake.json")
    server = serve(port=0, speed=5000)
    rows = []
    try:
        for case in cases():
            for retry in (bool(case.seed % 2), not bool(case.seed % 2)):
                world = World([], rng=random.Random(case.seed + 10000))
                body = FakeBody(world, address=f"127.0.0.1:{server.server_port}")
                body.scatter(tower.free, random.Random(case.seed))
                if body.move(*tower.park, CUP_OFF, 0) != "arrived":
                    raise RuntimeError(
                        "fake controller did not reach the starting park"
                    )
                rows.append(run_case(body, tower, policy, limits, case, retry, "fake"))
    finally:
        server.shutdown()
        server.server_close()
    print(json.dumps({"rows": rows, "summary": summarize(rows)}, indent=2))
    assert all(not row["false_recovery"] for row in rows)


if __name__ == "__main__":
    main()
