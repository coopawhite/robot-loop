"""The regression suite: the seed banks, the frozen matrix of cells every candidate runs, its cumulative table, and the
promotion gate."""

import re
from dataclasses import dataclass

from robot_loop.domain.physics import MODES
from robot_loop.domain.triage import arm, rate, wilson

TRAINING_SEEDS = tuple(range(1, 12))
REGRESSION_SEEDS = tuple(range(12, 22))
SEEDS = (7, 12, 13)
CAMERAS = {"look": "real", "servo": "seeded"}  # the suite's name for each lrmate_batch camera
LAYOUTS = ("jittered",)
PHYSICS = MODES  # lrmate_batch's physics values, its default first
N = 10
REGRESSION = "regression-"
HEADER = "| Version | Cell | Run | Towers | Level 0 placed |\n|---|---|---|---|---|"


@dataclass(frozen=True)
class Cell:
    seed: int
    camera: str
    layout: str = LAYOUTS[0]
    physics: str = PHYSICS[0]

    def __post_init__(self):
        if self.physics not in PHYSICS:
            raise ValueError(f"physics must be one of {PHYSICS}, not {self.physics!r}")

    @property
    def name(self) -> str:
        return "/".join((str(self.seed), self.camera, self.layout, self.physics))

    @property
    def regression(self) -> bool:
        return self.seed in REGRESSION_SEEDS


@dataclass(frozen=True)
class Result:
    """One suite run of one version in one cell: towers built of stack runs, and level-0 bricks placed of tried."""

    version: int
    cell: str
    run_id: str
    towers: tuple[int, int]
    level0: tuple[int, int]


def cells(seeds=SEEDS, cameras=tuple(CAMERAS), layouts=LAYOUTS, physics=PHYSICS[:1]) -> list[Cell]:
    return [Cell(s, c, lay, p) for s in seeds for c in cameras for lay in layouts for p in physics]


def cell_of(name: str) -> Cell:
    seed, camera, layout, physics = name.split("/")
    return Cell(int(seed), camera, layout, physics)


def row(cell: Cell, policy: str, n: int) -> dict:
    """The lrmate_batch row that runs one cell: n stack runs with no exploration."""
    out = {"task": "stack", "attempts": n, "seed": cell.seed, "explore_mm": 0, "policy": policy,
           "camera": CAMERAS[cell.camera]}
    return out | {"layout": cell.layout, "physics": cell.physics}


def cell_from_params(params: dict) -> Cell:
    cameras = {v: k for k, v in CAMERAS.items()}
    return Cell(int(params["seed"]), cameras[params.get("camera", "seeded")], params.get("layout", "fixed"),
                params.get("physics", "nominal"))  # runs from before these parameters ran fixed and nominal


def batch_id(seed: int, run_id: str, camera: str) -> str:
    """A batch's id; a regression-bank seed's batch carries the prefix that keeps it out of training and triage."""
    base = f"sim-real-{run_id}" if camera == "real" else f"sim-{run_id}"
    return REGRESSION + base if seed in REGRESSION_SEEDS else base


def held_out(ep) -> bool:
    return ep.batch_id.startswith(REGRESSION)


def result(version: int, cell: Cell, run_id: str, results: dict) -> Result:
    a = arm(run_id, "", results)
    return Result(version, cell.name, run_id, (a.stacked, a.runs), a.levels.get(0, (0, 0)))


def table_row(r: Result) -> str:
    return f"| v{r.version} | {r.cell} | `{r.run_id}` | {rate(*r.towers)} | {rate(*r.level0)} |"


def parse(text: str) -> list[Result]:
    """The results in a suite table, in its order."""
    out = []
    for m in re.finditer(r"^\| v(\d+) \| (\S+) \| `(\w+)` \| (\d+)/(\d+)[^|]*\| (\d+)/(\d+)", text, re.MULTILINE):
        v, cell, run_id, *k = m.groups()
        out.append(Result(int(v), cell, run_id, (int(k[0]), int(k[1])), (int(k[2]), int(k[3]))))
    return out


def pooled(results: list[Result], version: int) -> dict[str, tuple[tuple[int, int], tuple[int, int]]]:
    """Each cell's towers and level-0 placed for one version, summed over every suite run of it."""
    out: dict[str, tuple[tuple[int, int], tuple[int, int]]] = {}
    for r in {r.run_id: r for r in results if r.version == version}.values():
        (tk, tn), (lk, ln) = out.get(r.cell, ((0, 0), (0, 0)))
        out[r.cell] = ((tk + r.towers[0], tn + r.towers[1]), (lk + r.level0[0], ln + r.level0[1]))
    return out


def gate(candidate: dict, incumbent: dict) -> dict[str, str]:
    """Each of the incumbent's cells with "pass" or why it fails.

    A cell passes when the candidate's Wilson lower bound on towers and on level-0 placed are each at least the
    incumbent's, so promotion needs every cell to pass."""
    out = {}
    for cell, inc in sorted(incumbent.items()):
        if cell not in candidate:
            out[cell] = "not run"
            continue
        worse = [
            f"{what} {rate(*c)} below {rate(*i)}"
            for what, c, i in zip(("towers", "level 0"), candidate[cell], inc)
            if wilson(*c)[0] < wilson(*i)[0]
        ]
        out[cell] = "; ".join(worse) or "pass"
    return out


def verdicts(results: list[Result], incumbent: int) -> dict[str, dict[str, str]]:
    """Every other version's gate against the incumbent per cell; a regression-bank cell says only pass or fail."""
    inc = pooled(results, incumbent)
    out = {}
    for version in sorted({r.version for r in results} - {incumbent}):
        gated = gate(pooled(results, version), inc)
        out[f"v{version}"] = {
            cell: ("pass" if v == "pass" else "fail") if cell_of(cell).regression else v for cell, v in gated.items()
        }
    return out


def promote(verdicts: dict[str, str]) -> bool:
    return bool(verdicts) and all(v == "pass" for v in verdicts.values())
