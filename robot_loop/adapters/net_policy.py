"""A small Gaussian MLP policy in PyTorch, trained with clipped policy gradients, and loaded as a policy file.

Two heads share nothing: the pick net sees the brick, the place net sees the brick and the level.
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import torch
from torch import nn

from robot_loop.domain import bandit
from robot_loop.domain.model import Block, Correction

HIDDEN = 64


def mlp(inputs: int, outputs: int) -> nn.Sequential:
    net = nn.Sequential(
        nn.Linear(inputs, HIDDEN),
        nn.Tanh(),
        nn.Linear(HIDDEN, HIDDEN),
        nn.Tanh(),
        nn.Linear(HIDDEN, outputs),
    )
    nn.init.zeros_(net[-1].weight)
    nn.init.zeros_(net[-1].bias)
    return net


class Gaussian(nn.Module):
    """Mean corrections from the observation, with one learned spread per action; it starts at zero, as version 0."""

    def __init__(self, std: float = 0.6):
        super().__init__()
        inputs = len(bandit.observe(Block("", "", 0, 0, 0, 0), 0))
        self.pick = mlp(bandit.PICK_INPUTS, 3)
        self.place = mlp(inputs, bandit.ACTIONS - 3)  # the place head returns dx, dy and angle
        self.log_std = nn.Parameter(
            torch.full((bandit.ACTIONS,), float(torch.log(torch.tensor(std))))
        )

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return torch.cat(
            [self.pick(obs[..., : bandit.PICK_INPUTS]), self.place(obs)], dim=-1
        )

    def dist(self, obs: torch.Tensor) -> torch.distributions.Normal:
        return torch.distributions.Normal(self(obs), self.log_std.exp())

    def mean(self, obs: list[float]) -> list[float]:
        with torch.no_grad():
            return self(torch.tensor(obs, dtype=torch.float32)).tolist()


@dataclass
class Learner:
    """Samples actions and improves the policy from batches of (observation, action, reward)."""

    net: Gaussian | None = None
    lr: float = 1e-2
    epochs: int = 4
    clip: float = 0.2
    seed: int = 0

    def __post_init__(self):
        torch.manual_seed(self.seed)
        if self.net is None:
            self.net = Gaussian()
        self.opt = torch.optim.Adam(self.net.parameters(), lr=self.lr)

    def act(self, obs: list[float]) -> list[float]:
        with torch.no_grad():
            return (
                self.net.dist(torch.tensor(obs, dtype=torch.float32)).sample().tolist()
            )

    def learn(self, rows: list[dict]) -> dict:
        """One clipped update from a batch; a batch of fewer than two rows has no spread and is skipped."""
        if len(rows) < 2:
            return {
                "reward": rows[0]["reward"] if rows else 0.0,
                "loss": None,
                "std": [round(float(s), 3) for s in self.net.log_std.detach().exp()],
            }
        obs = torch.tensor([r["obs"] for r in rows], dtype=torch.float32)
        act = torch.tensor([r["action"] for r in rows], dtype=torch.float32)
        rew = torch.tensor([r["reward"] for r in rows], dtype=torch.float32)
        adv = (rew - rew.mean()) / (rew.std() + 1e-6)
        with torch.no_grad():
            old = self.net.dist(obs).log_prob(act).sum(-1)
        for _ in range(self.epochs):
            ratio = (self.net.dist(obs).log_prob(act).sum(-1) - old).exp()
            loss = -torch.min(
                ratio * adv, ratio.clamp(1 - self.clip, 1 + self.clip) * adv
            ).mean()
            self.opt.zero_grad()
            loss.backward()
            self.opt.step()
        return {
            "reward": float(rew.mean()),
            "loss": float(loss.detach()),
            "std": [round(float(s), 3) for s in self.net.log_std.detach().exp()],
        }


def save(net: Gaussian, path) -> None:
    torch.save(net.state_dict(), path)


def load_net(path) -> Gaussian:
    net = Gaussian()
    net.load_state_dict(torch.load(path, weights_only=True))
    net.eval()
    return net


@dataclass
class NetPolicy:
    """A policy file backed by the network: the same `correction(block)` and `place(kind, level)` as `Policy`.

    `place` uses the brick from the last `correction` call, which an attempt always makes first."""

    version: int
    net: Gaussian
    hover_mm: float = 50.0
    seat_mm: float = 0.0
    trained_on: tuple[str, ...] = ()
    default: Correction = field(default_factory=Correction)
    target_angle: float = 0.0
    corrections: dict = field(default_factory=dict)
    block: Block | None = None

    def correction(self, block: Block) -> Correction:
        self.block = block
        return self._both(0)[0]

    def place(self, kind: str, level: int) -> Correction:
        return (
            self._both(level)[1]
            if self.block is not None and self.block.kind == kind
            else self.default
        )

    def _both(self, level: int) -> tuple[Correction, Correction]:
        return bandit.corrections(
            self.net.mean(bandit.observe(self.block, level)),
            self.block.angle,
            self.target_angle,
        )


def load(json_path) -> NetPolicy:
    """The network saved beside a policy file as v<N>.pt."""
    path = Path(json_path)
    d = json.loads(path.read_text())
    return NetPolicy(
        version=d["version"],
        net=load_net(path.with_suffix(".pt")),
        hover_mm=d["hover_mm"],
        trained_on=tuple(d["trained_on"]),
    )
