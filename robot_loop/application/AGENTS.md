# robot_loop/application/

The use cases: the loops that drive a body and publish what happened. They reach the outside world only through the ports in `robot_loop/ports.py`.

- `attempt.py` runs one attempt through any `Body`.
- `batch.py` runs a batch of randomised attempts on the pretend or simulated arm.
- `robot_run.py` runs a policy on an arm, attended or unattended.
- `stack_run.py` runs stack and unstack runs, one attempt per block, and cycles of both.
- `train_bandit.py` trains a policy on one-step episodes, a batch at a time.
- `publish.py` sends a bundle to a sink, with its manifest last.

## Rules

- Import only `robot_loop.domain`, `robot_loop.ports` and the standard library. `tests/test_architecture.py` enforces this.
- Take input and output as arguments: a port, or a plain function such as `keep(episode)` or `ask(prompt)`.
- A rule that needs no port belongs in `robot_loop/domain/`.
