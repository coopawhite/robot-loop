# Pitch and demo

Read `docs/orchestration.md`, `docs/decisions.md` and the plan page at https://robot-loop-plan.cooperjwhite0.workers.dev.

## The story

A 2010-era industrial arm with a suction cup and webcams gets better at a real task from its own attempts. Every attempt is published once. Cloudflare turns it into tables, Alloy explains why failures happen, agents propose the fix, and a new version only reaches the arm when it beats the last one. The proof is one chart: success per policy version on the same test setups, with the baseline first.

## Steps

1. Build the chart from `robot_loop/cmd/report.py --from basin`, or from `robot_loop/cmd/query.py` with the success-per-version query in the `failure-analysis` skill.
2. Pick one failure the agents found and fixed, with its before-and-after numbers and the Alloy explanation.
3. Plan a two-minute live demo: one unattended attempt on the arm, the row appearing in the tables, and the triage report.
4. Submit by 18:30, and export the Antioch runs with `uv run antioch scenario download RUN_ID` before Sunday night.
