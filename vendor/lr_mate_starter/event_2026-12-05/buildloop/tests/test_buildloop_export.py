"""buildloop.export (exporter agent, 5 Dec): pretend-cell sessions -> robot-loop episode rows, checked with the
team's own reader (robot_loop.domain.log.from_line builds their strict Episode, so any extra key, unknown outcome,
cause or task fails here).

    cd /home/claude/kit && python3 -m pytest -q tests/test_buildloop_export.py
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import asdict, fields

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
TEAM = os.environ.get("ROBOT_LOOP", "/home/claude/robot-loop")
for p in (ROOT, HERE):
    if p not in sys.path:
        sys.path.insert(0, p)

from buildloop import export as X  # noqa: E402
from buildloop.simworld import SimCell  # noqa: E402

FOUR = [("D7", "khaki"), ("D7", "khaki"), ("D2", "yellow"), ("D2", "yellow")]


def team():
    """The team's reader, imported from their checkout (pure standard library)."""
    if not os.path.isdir(os.path.join(TEAM, "robot_loop")):
        pytest.skip(f"robot-loop checkout not found at {TEAM}")
    if TEAM not in sys.path:
        sys.path.insert(0, TEAM)
    try:
        from robot_loop.adapters import local
        from robot_loop.domain import log, model, stack
    except ImportError as e:
        pytest.skip(f"robot-loop's reader would not import here ({e})")
    return log, model, stack, local


def build(text, seed, origin=None, keep_clear="default"):
    from test_buildloop_e2e import Run
    cell = SimCell(seed=seed)
    kw = {} if keep_clear == "default" else {"keep_clear": keep_clear}
    if origin is not None:
        kw["avoid"] = [(origin[0], origin[1], 0.0, 540.0, 84.0)]
    cell.scatter(FOUR, seed=seed, **kw)
    run = Run(cell, tmp=tempfile.mkdtemp(prefix="buildloop_export_"))
    out = run.build(text, **({"origin": origin} if origin is not None else {}))
    assert out["ok"], (out["why"], run.text())
    return run.session.dir


@pytest.fixture(scope="module")
def tower_session():
    return build("build a tower 4 bricks high", seed=4)


@pytest.fixture(scope="module")
def wall_session():
    return build("build a wall 4 bricks long", seed=1, origin=(-189.5, 545.0, 0.0), keep_clear=None)


def lines(paths):
    out = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            out += [l for l in f.read().splitlines() if l.strip()]
    return out


def check_rows(paths, source="fake"):
    """Every written line through the team's from_line (strict Episode); returns the episodes."""
    log, model, _, _ = team()
    keys = {f.name for f in fields(model.Episode)}
    eps = []
    for line in lines(paths):
        d = json.loads(line)
        assert set(d) == keys, set(d) ^ keys
        ep = log.from_line(line)                                   # raises on anything their reader rejects
        assert log.to_line(ep) == line                              # byte-identical round trip
        assert ep.source == source and ep.truth is None and ep.policy_version == 0
        assert ep.block.kind in ("khaki_tall_2x4", "yellow_2x4")
        assert ep.block.colour == {"khaki_tall_2x4": "khaki", "yellow_2x4": "yellow"}[ep.block.kind]
        for a in [ep.block.angle, ep.target.angle] + [s["angle"] for s in ep.seen]:
            assert -90.0 < a <= 90.0
        assert all(s["kind"] in ("khaki_tall_2x4", "yellow_2x4") for s in ep.seen)
        assert ep.time.endswith("+00:00") and ep.ended_at >= ep.time and ep.time[:10] in os.path.basename(
            [p for p in paths if line in open(p, encoding="utf-8").read()][0])
        for m in ep.moves:                                          # heights above PR[21], not WORLD z
            assert len(m["to"]) == 5 and 0.0 <= m["to"][2] <= 500.0 and m["to"][3] in (0, 1, 2)
        if ep.outcome == "placed":
            assert ep.cause == ""
        eps.append(ep)
    return eps


def test_tower_of_4_is_one_stack_run_the_team_counts_as_built(tower_session):
    _, _, stack, local = team()
    out_dir = tempfile.mkdtemp(prefix="export_out_")
    res = X.export_session(tower_session, out_dir, source="fake")
    assert res["files"] and not res["skipped"], res["readme"]
    eps = check_rows(res["files"])
    assert len(eps) == len(res["rows"]) >= 4
    assert {e.task for e in eps} == {"stack"} and len({e.stack_id for e in eps}) == 1 and eps[0].stack_id
    by_level = {}
    for e in eps:
        by_level.setdefault(e.level, e)
    assert sorted(by_level) == [0, 1, 2, 3]
    assert tuple(by_level[i].block.kind for i in range(4)) == stack.ORDER
    for i, h in enumerate((0.0, 76.8, 153.6, 192.0)):
        assert abs(by_level[i].target.surface - h) < 0.01
    # bricks picked off the sheet: top = body height above PR[21]
    assert abs(by_level[2].block.top - 38.4) < 3 and abs(by_level[1].block.top - 76.8) < 3
    # the team's own tools read the folder and count the tower as built
    rows = local.read_rows(os.path.join(out_dir, "runs"))
    assert len(rows) == len(eps) and stack.stack_rate(rows, len(stack.ORDER)) == 1.0
    # exporting again writes nothing twice
    again = X.export_session(tower_session, out_dir, source="fake")
    assert again["new"] == 0 and len(lines(again["files"])) == len(eps)
    with open(os.path.join(out_dir, "README.txt"), encoding="utf-8") as f:
        assert len(f.read().splitlines()) == 2


def test_wall_goes_as_place_so_the_stack_rate_is_untouched(wall_session):
    _, _, stack, local = team()
    out_dir = tempfile.mkdtemp(prefix="export_out_")
    res = X.export_session(wall_session, out_dir)
    eps = check_rows(res["files"])
    assert eps and {e.task for e in eps} == {"place"} and {e.stack_id for e in eps} == {""}
    assert not res["stack_ids"]
    assert stack.stack_rate(local.read_rows(os.path.join(out_dir, "runs")), 4) == 0.0   # no stack runs at all
    assert all("wall" in e.note for e in eps)


def test_bricks_with_no_team_kind_and_unseen_steps_are_skipped_and_counted(tower_session, tmp_path):
    """A tan D2 has no robot-loop block; a step with no picture has no verdict.  The tower then is not the
    team's 4-high tower any more, so what is left goes out as place."""
    sess = tmp_path / "tan_session"
    shutil.copytree(tower_session, sess)
    events = [json.loads(l) for l in open(sess / "steps.jsonl", encoding="utf-8") if l.strip()]
    for e in events:
        for b in e.get("bricks") or []:
            if b["id"] == "yellow_D2_2":
                b["colour"] = "tan"
    last = max(i for i, e in enumerate(events) if e["kind"] == "result")
    extra = dict(events[last], outcome="not_seen", attempt=9, t=events[last]["t"] + 1)
    events.insert(last + 1, dict(next(e for e in events if e["kind"] == "plan"), attempt=9,
                                 placement=extra["placement"], t=extra["t"] - 0.5))
    events.insert(last + 2, dict(next(e for e in events if e["kind"] == "execute"), placement=extra["placement"],
                                 t=extra["t"] - 0.2))
    events.insert(last + 3, extra)
    with open(sess / "steps.jsonl", "w", encoding="utf-8") as f:
        f.write("".join(json.dumps(e) + "\n" for e in events))
    out_dir = tmp_path / "out"
    res = X.export_session(str(sess), str(out_dir))
    sk = res["skipped"]
    assert sk.get("tan D2: no team block of that kind") == 1, sk
    assert any(w.startswith("not_seen") for w in sk), sk
    eps = check_rows(res["files"])
    assert eps and {e.task for e in eps} == {"place"} and not res["stack_ids"]
    readme = (out_dir / "README.txt").read_text()
    assert "tan D2" in readme and "not_seen" in readme


def test_pretend_cell_steps_never_go_out_as_robot(tower_session, tmp_path):
    res = X.export_session(tower_session, str(tmp_path), source="robot")
    assert not res["rows"] and not res["files"]
    assert all("not a real-arm run" in w for w in res["skipped"]), res["skipped"]
    with pytest.raises(ValueError):
        X.export_session(tower_session, str(tmp_path), source="antioch")


def test_outcome_mapping_reuses_evaluate():
    from buildloop import evaluate as E
    from buildloop.types import StepResult
    _, model, _, _ = team()
    assert set(X.OUTCOMES) == set(model.OUTCOMES) and set(X.CAUSES) == set(model.CAUSES)
    for o, kw in [("misplaced", dict(err_xy=7.0, err_top=0.5)), ("misplaced", dict(err_xy=14.0, err_top=0.0)),
                  ("not_seated", dict(err_xy=2.0, err_top=6.8)), ("not_lifted", {}), ("dropped", {}),
                  ("knocked", dict(err_xy=1.0, err_top=0.0)), ("move_failed", {})]:
        r = StepResult(0, "b", o, **kw)
        team_word = E.to_robot_loop(r)
        cause = X._cause(r, team_word, "")
        model.Episode("i", "fake", 0, "t", model.Block("khaki", "khaki_tall_2x4", 0, 0, 0, 76.8),
                      model.Target(0, 0), model.Correction(), team_word, cause=cause)
    assert X._cause(StepResult(0, "b", "move_failed"), "move_failed", "TOUCH2 timed out") == "out_of_reach"
    assert X.fold(-89.64) == -89.64 and X.fold(90.0) == 90.0 and X.fold(-90.0) == 90.0 and X.fold(181.0) == 1.0


def test_command_line(tower_session, tmp_path):
    r = subprocess.run([sys.executable, "-m", "buildloop.export", tower_session, str(tmp_path)], cwd=ROOT,
                       capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
    assert "runs/fake" in r.stdout and (tmp_path / "kit" / os.path.basename(tower_session) / "log.jsonl").is_file()
    check_rows([str(p) for p in (tmp_path / "runs" / "fake").glob("*.jsonl")])


def _team_main(tmp_path):
    """robot-loop's import_kit adapter (PR #74): from the checkout if it has it, else from origin/main."""
    if os.path.isfile(os.path.join(TEAM, "robot_loop", "adapters", "kit.py")):
        return TEAM
    dest = tmp_path / "robot-loop-main"
    dest.mkdir()
    try:
        arch = subprocess.run(["git", "-C", TEAM, "archive", "origin/main", "robot_loop"], capture_output=True,
                              timeout=60, check=True).stdout
        subprocess.run(["tar", "-x", "-C", str(dest)], input=arch, check=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as e:
        pytest.skip(f"robot-loop's import_kit adapter (PR #74) is not in the checkout and origin/main can't be read ({e})")
    if not (dest / "robot_loop" / "adapters" / "kit.py").is_file():
        pytest.skip("robot-loop main has no robot_loop/adapters/kit.py (PR #74) yet")
    return str(dest)


def test_session_log_is_readable_by_the_teams_import_kit(wall_session, tmp_path):
    """import_kit's reader takes kit/<session>/ as a kit run log: every buildloop event lands on /kit/log at its
    real time.  (Run in a subprocess so a second copy of robot_loop can't clash with the one imported above.)"""
    src = _team_main(tmp_path)
    res = X.export_session(wall_session, str(tmp_path / "out"))
    n = len([l for l in open(os.path.join(wall_session, "steps.jsonl"), encoding="utf-8") if l.strip()])
    code = ("import sys, json; sys.path.insert(0, sys.argv[1]); from pathlib import Path\n"
            "from robot_loop.adapters import kit as K\n"
            "m, f, a = K.read(Path(sys.argv[2]))\n"
            "print(json.dumps({'n': sum(1 for t, _, _ in m if t == '/kit/log'), 'first': min(t for _, t, _ in m),"
            " 'files': sorted(a)}))")
    r = subprocess.run([sys.executable, "-I", "-c", code, src, res["kit_dir"]], capture_output=True, text=True,
                       timeout=120)
    if r.returncode != 0 and "ModuleNotFoundError" in r.stderr:
        pytest.skip("robot-loop's kit adapter needs a package not installed here: " + r.stderr.splitlines()[-1])
    assert r.returncode == 0, r.stderr
    got = json.loads(r.stdout)
    first = json.loads(open(os.path.join(wall_session, "steps.jsonl"), encoding="utf-8").readline())["t"]
    assert got["n"] == n and abs(got["first"] / 1e9 - first) < 1.5
    assert any(f.endswith("log.txt") for f in got["files"])
