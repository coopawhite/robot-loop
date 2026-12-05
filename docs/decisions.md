# Decisions

The choices the project is built on, each with its reason, so nobody spends the day reopening them.

## The arm is driven one move at a time

The R-30iA Mate controller has no direct PC control feed. Software writes five numbers (X, Y, height, cup and wrist angle) into registers, and the TOUCH program makes one straight-line move at 100 mm/s times the speed override, which takes a few seconds. The arm can run unattended with the cameras watching, so batches of real attempts are possible.

## No frame-level VLA

A vision-language-action model nudges an arm many times a second and learns from smoothly recorded demonstrations. This arm takes one move every few seconds and has no teleoperation device. A coarse VLA is the task layer instead: a vision model reads the instruction for the tower order, and the camera pictures for each next brick, and the stack rules check every choice (`docs/specs/planner.md`).

## The task is written, and the skill is learned

The task layer decides which block goes where. It is a plain function, or a language model turning an instruction into steps. The skill layer carries out one pick and place, and the policy learns a correction to the camera's position for each block kind, rewarded by whether the block was placed. Every task is a sequence of pick-and-place steps, so the skill learned in one task carries over to the others.

## Reinforcement learning at the scale of an attempt

The learner is a contextual bandit: for each block kind it averages the corrections of the attempts that placed, weighting real attempts at 1.0 and simulated and pretend ones at 0.2. It is the attempt-level version of π*0.6's idea of copying the moments that went better than expected. A small value model predicting success before an attempt would turn it into advantage weighting.

## Simulation is a supporting source

Antioch's scenes check reach, kinematics and pick accuracy, and produce attempts in volume. They model blocks as boxes and suction as a rule, so stud seating and seal quality can only be learned on the real arm.

## One store, two readers

Every attempt is published once to R2 as a bundle, and R2 is the source of truth. A Cloudflare Worker turns bundles into Iceberg tables, which answer how often things happen with SQL. Alloy, the event's host, imports the same bundles and answers why failures happen. The two are joined on `episode_id`, and the tables can always be rebuilt from R2.

## Labels are append-only

An attempt's first label comes from the judge or the operator. Every later label is a new row, written as its own bundle beside the attempt's files, and the newest label per attempt is true. Workers AI suggests a cause for each failure in a separate reviews table, and never overrides a person's label.

## Agents propose, and people approve

The improvement agents count failure modes in the tables, ask Alloy for root causes, and open pull requests that change the code, the simulator or the policy. A person approves anything that reaches the arm, and a new policy version reaches the arm only after it beats the last one on the same test setups.
