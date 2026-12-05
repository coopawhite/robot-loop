"""Seeded, one-shot fault decisions for simulation adapters."""

from dataclasses import dataclass
from random import Random


@dataclass
class Fault:
    kind: str
    rate: float
    rng: Random
    fired: bool = False
    effective_probability: float | None = None
    draw: float | None = None

    def inject(self, event: str, severity: float = 1.0) -> bool:
        if self.fired or event != self.kind:
            return False
        self.effective_probability = self.rate * severity
        self.draw = self.rng.random()
        self.fired = self.draw < self.effective_probability
        return self.fired


class FaultyObservation:
    """Change the policy's observation while leaving simulator truth intact."""

    def __init__(self, body, fault: Fault, bias_mm: float):
        self.body = body
        self.fault = fault
        self.bias_mm = bias_mm
        self.biased = False

    def __getattr__(self, name):
        return getattr(self.body, name)

    def look(self):
        from dataclasses import replace

        from robot_loop.ports import NoSheet

        seen = self.body.look()
        if self.fault.inject("camera_dropout"):
            raise NoSheet("injected camera dropout")
        self.biased = self.fault.inject("camera_bias") or self.biased
        if self.biased:
            return [replace(block, x=block.x + self.bias_mm) for block in seen]
        return seen
