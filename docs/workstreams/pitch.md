# Pitch and demo

Read `docs/orchestration.md`, `docs/decisions.md` and the plan page at https://robot-loop-plan.cooperjwhite0.workers.dev.

## The story

A 2010-era industrial arm with a suction cup and webcams gets better at stacking four blocks from its own attempts. Every attempt is published once. Cloudflare turns it into tables, Alloy explains why failures happen, agents propose the fix, and a new version only reaches the arm when it beats the last one. The proof is one chart: the stack rate per policy version on the real arm, with version 0 first.

## Steps

1. Build the chart from the stack rate per version in `robot_loop/cmd/report.py --from basin`.
2. Pick one failure the agents found and fixed, with its before-and-after numbers and the Alloy explanation.
3. Plan a two-minute live demo: one unattended stack run on the arm, the row appearing in the tables, and the triage report.
4. Submit by 18:30, and export the Antioch runs with `uv run antioch scenario download RUN_ID` before Sunday night.
