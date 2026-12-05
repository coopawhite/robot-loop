# The coarse VLA and the closed loop

The task layer can be a vision model: it reads an instruction for the tower order, and the table's pictures and the bricks the cameras see for each next brick. The stack rules stay in charge of every step, and the learned policy still corrects every pick and place. The closed loop then explores, trains, evaluates and keeps a version with no person in the loop, on the pretend arm and in the sim.

## The model

`robot_loop/ports.py` holds `VisionModel.answer(prompt, images) -> str`. `robot_loop/adapters/vla.py` provides it through your own `claude` or `grok` CLI in headless mode, signed in as you, so no API key is read. Each call runs once from an empty temporary folder, with a short system prompt and no tools, hooks, memory, web search or saved session, and sends the prompt and each JPEG as image blocks.

| Planner | Command | Timeout |
|---|---|---|
| `claude` | `claude -p --input-format stream-json --output-format stream-json --verbose --tools "" --no-session-persistence --setting-sources ""` with hooks off, the message on stdin | 60 s |
| `grok` | `grok --prompt-json BLOCKS --output-format json --no-memory --no-subagents --disable-web-search --tools "" --no-plan --max-turns 3`, the system prompt also leading the message, because Cursor-managed grok ignores a replaced one | 120 s |

`--planner-model` passes `--model` to the CLI; empty keeps the CLI's default. The CLIs run on your machine only, so the sim runs the rule planner.

## The tower order

At the start of a run the model gets the instruction and the kinds on the table with their counts, and answers `{"order": [kinds, bottom first]}`. The order is used only when it is non-empty and asks for no kind more often than the table holds it. Otherwise the run doesn't start.

## Each stack step

Before each stack step the rules find their own step. When they find none, the run stops as it does without a model. Otherwise the model gets the instruction, the order, what is placed, the stack spot, the numbered bricks the cameras see and the pictures taken after the last move, and answers `{"block": n, "reason": "..."}`.

- The step takes brick `n` when it is of the kind the tower takes next and stands more than 32 mm from the stack spot. The target and level stay the rules'.
- Any other answer, an unreadable one, or a model that fails or times out gives the rules' step.
- Each stack step records who chose it in the attempt's `note`: `planner <claude|grok>: brick n: <reason>`, or `planner rule: <why>`. Unstack steps have one legal brick, so the model isn't asked and the note stays empty. The tables already carry `note`, so no schema changes.

## The closed loop

`robot_loop/application/improve.py` runs one round on any scene:

1. Explore: `explore` stack and unstack cycles with the current version and `explore_mm` of exploration.
2. Train the candidate from the explored attempts and every earlier one in the run, and number it with a version no earlier candidate has had.
3. Evaluate the current version and the candidate for `eval` cycles each, with no exploration.
4. Keep the candidate when `stack.beats` says so: a higher stack rate, or on a tie, a higher share of placed stack steps. Otherwise keep the current version.

Every cycle is one stack run and one unstack run from a prescribed scene. Before each cycle the body is prepared from that cycle's seed, which sets the layout and resets the sensor noise, so each version's kth eval cycle starts from the same scene and noise whatever failed in the cycles before. A run that stops early ends its cycle. Explore cycle k of round n uses seed `1000 * (seed + n) + k`, and eval cycle k uses seed `1000 * (seed + n) + 500 + k`, so a round runs at most 500 of each. The hidden camera error stays fixed for the whole run.

Every evaluated candidate is saved under its own version with whether it was kept, so no two policies share a `policy_version` in the rows. `cmd/improve` keeps every candidate in `<out>/candidates/` and each kept one also in `<out>/policies/`, and numbers past both, so a restarted run never reuses a number. The `lrmate_improve` scenario numbers from the next free version in `policies/` and uploads every candidate as `v<N>.json`, its description saying whether it was kept. A kept version reaches `policies/` only in a pull request, and the real arm runs only what `policies/AGENTS.md` allows.
