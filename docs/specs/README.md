# Specs

The contracts the repo builds towards. Each spec ends with the checks that prove it holds; code is done when those checks pass.

| Spec | What it fixes |
|---|---|
| [stacking.md](stacking.md) | The challenge task: the blocks, the stack contract every stream builds against, and its checks |
| [collision.md](collision.md) | The collision guard every real move passes before it is sent, and the cell file it reads |
| [architecture.md](architecture.md) | The core, its one port, and the adapters that plug into it |
| [policy.md](policy.md) | The policy file every body loads |
| [episode-log.md](episode-log.md) | The row written for every attempt, real or simulated |
| [sim.md](sim.md) | The Antioch scenarios, from loading the arm to batches of attempts |
| [pipeline.md](pipeline.md) | Publishing telemetry to R2 and the Cloudflare pipeline that turns it into tables and AI reviews |
| [query.md](query.md) | Reading the tables with SQL and Alloy, joined on the episode id |
| [data.md](data.md) | Where every row, picture and policy goes, and how a real batch is captured |
| [agents.md](agents.md) | The simulation keeper and robot triage agents |
