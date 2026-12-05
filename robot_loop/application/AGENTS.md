# robot_loop/application/

The use cases: the loops that drive a body and publish what happened. They reach the outside world only through the ports in `robot_loop/ports.py`.

- `attempt.py` runs one attempt through any `Body`.
- `batch.py` runs a batch of randomised single-block attempts on the pretend or simulated arm, publishing each as it ends.
- `robot_run.py` runs a policy on an arm for the place task, attended (`run`) or unattended (`run_auto`).
- `stack_run.py` runs stack and unstack runs, one attempt per block, attended (`run_stack`) or unattended in cycles (`run_stack_auto`, `run_cycles`).
- `cell_check.py` looks at the cell before a stack or unstack run's first move, printing each problem until the cell is set up or the operator stops.
- `train_bandit.py` trains a policy on one-step episodes, one batch at a time.
- `publish.py` sends a bundle or a label to a sink, with its manifest last.

The opt-in `attempt(..., grip_check=...)` compares the grip signal at contact and after vertical lift, or looks for a matching block on the table after lift. Failure retracts at the source with suction off and returns the attempt to its caller.

## Rules

- Import only `robot_loop.domain`, `robot_loop.ports` and the standard library. `tests/test_architecture.py` enforces this.
- Take input and output as arguments: a port, or a plain function such as `keep(episode)` or `ask(prompt)`.
- A rule that needs no port belongs in `robot_loop/domain/`.
