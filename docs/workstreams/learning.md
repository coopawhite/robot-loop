# Learning and data

Read `AGENTS.md`, `docs/specs/stacking.md`, `docs/specs/policy.md`, `docs/specs/pipeline.md`, `docs/specs/query.md` and the `failure-analysis` and `robot-triage` skills.

## Goal

After every real batch, a new policy version is trained from the tables, and the stack rate per version comes out of one query.

## Steps

1. Add `task`, `level` and `stack_id` to the `robot.episodes` schema through `scripts/cloudflare/setup.sh streams`, once the stack stream's bundle change lands.
2. Train the next version per block for picks and per `name@level` for places. Start from the average correction of placed steps. Then also learn directly from the error the cameras saw between where a block landed and its target, so that failed steps teach too. Real attempts weigh more than sim attempts. `train --foundation` fits the camera correction once across every block kind, so a kind with too few attempts of its own starts from what the others taught.
3. Add the stack rate per version, and the step success per level, to `report` and to the `failure-analysis` queries.
4. Connect Alloy to the bundles under `raw/` in `robot-loop`, and use it in the triage after each batch.
5. Promote a version to the arm only when its stack rate beats the current version's. Tell Alastair which file to run.

## Owns

`robot_loop/domain/learn.py`, `robot_loop/cmd/train.py`, `robot_loop/cmd/report.py`, `robot_loop/cmd/query.py`, `policies/`, `pipeline/`, `scripts/cloudflare/`, `robot_loop/adapters/basin.py`, `robot_loop/adapters/bundles.py`, `.agents/skills/failure-analysis/` and `.agents/skills/robot-triage/`.

## Report

The stack rate per version on the real arm and in the sim, and the failure each version fixed.
