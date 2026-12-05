# Grip check, issue #155

The fake controller benchmark ran 108 complete pick-and-place attempts with v0. Each of 12 held-out seeds (29155–29166) supplied a clean pick, a suppressed seal, and a release at vertical lift for each of three check modes. The seed determines the block kind and position, camera noise, and randomized arm order. The fake controller was bound to loopback at speed 50. The fake scene uses zero systematic camera bias and its default 0.5 mm noise.

| Mode | Empty carries on injected faults (95% Wilson) | Clean placements (95% Wilson) | Median paired clean-step change (95% bootstrap, n=12) |
|---|---:|---:|---:|
| v0 | 24/24 (86.2–100%) | 12/12 (75.7–100%) | Reference |
| Grip signal | 0/24 (0–13.8%) | 12/12 (75.7–100%) | −21 ms (−50 to +23) |
| Table observation | 0/24 (0–13.8%) | 12/12 (75.7–100%) | −33 ms (−76 to +22) |

Timing measures the entire attempt, including loopback controller polling. The randomized order mixes starting poses because the controller retains the previous move's final pose. The intervals include zero. Both the signal and the table observation read simulated state. The observation sees a visible match anywhere on the table and depends on full visibility and unique block identity. A hidden block or a matching spare can invalidate the inference. Neither arm models sensor latency or proves that a camera can see a real dropped block.

Run the two commands in separate terminals from the repository root. The benchmark writes one JSON object containing all trials and the summary.

```bash
python3 vendor/lr_mate_starter/python/fake_robot.py --port 18085 --speed 50
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/grip-check/benchmark.py --port 18085 > fake-results.json
```

The Antioch scenario follows the same injection and scoring protocol on the simulated arm. It places the tool at a fixed starting pose before each trial. Its table observation reads simulated object poses. Run the one-seed smoke and ten-seed comparison in the assigned session using the commands in [sim/AGENTS.md](../../../sim/AGENTS.md). Record the Antioch run links and check both fault strata, clean controls, and retreat moves before promoting the result. The current scope ends at a failed attempt and empty-cup retreat. Policy-driven recovery beyond that point is tracked in #151.

For hardware validation, Alastair needs to identify the switch and its DI mapping, verify a trustworthy input over the web protocol, and validate visibility after lift. The real-arm adapter has no grip-signal implementation.
