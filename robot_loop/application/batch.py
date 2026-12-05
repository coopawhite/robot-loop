"""A batch of randomised attempts, each published as a bundle as soon as it ends."""

import random

from robot_loop.application.attempt import attempt
from robot_loop.application.publish import publish_telemetry
from robot_loop.domain.bundle import with_images
from robot_loop.domain.model import Episode
from robot_loop.domain.policy import Policy
from robot_loop.ports import Scene, TelemetrySink


def run_batch(
    body: Scene,
    policy: Policy,
    attempts: int,
    rng: random.Random,
    explore_mm: float,
    sink: TelemetrySink,
    source: str,
    keep=lambda ep: None,
    cancelled=lambda: None,
    batch_id: str = "",
) -> list[Episode]:
    episodes = []
    for _ in range(attempts):
        cancelled()
        target, truth = body.randomise(rng)
        ep = attempt(body, policy, body.look()[0], target, source, explore_mm, rng, truth=truth, batch_id=batch_id)
        t = with_images(ep, body.images(), body.camera_setups())
        publish_telemetry(sink, t)
        keep(t.episode)
        episodes.append(t.episode)
    return episodes
