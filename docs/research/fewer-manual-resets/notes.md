# Can a second observation avoid a manual reset?

A single extra read from the same pose cleared an injected one-frame empty view in the fake world. The baseline and candidate each paused on every cycle with persistent loss, a tower mismatch, or repeated step failures. **Verdict: pitch-slide only.**

| Case | v0 reset requests per 100 (Wilson 95%) | v0 + one extra read per 100 (Wilson 95%) |
| --- | ---: | ---: |
| No injected fault | 0 (0–3.7) | 0 (0–3.7) |
| First read empty | 100 (96.3–100) | 0 (0–3.7) |
| Every read empty | 100 (96.3–100) | 100 (96.3–100) |
| Unexpected block on the tower spot | 100 (96.3–100) | 100 (96.3–100) |
| Three failed steps with injected camera bias | 100 (96.3–100) | 100 (96.3–100) |

Each row uses the same 100 layout seeds (0–99) in both arms, with one fresh cycle per seed and identical v0 policy. The existing cycle loop calls a research callback on a pause. The callback counts a human reset request and ends that cycle. The table reports rates conditional on each injected case. The experiment does not estimate the mix of faults in service. The candidate reads again at most once per empty observation. The persistent and mismatch cases assert that neither version attempts any motion. The existing loop emits the same message for missing blocks and a mismatch, so the harness distinguishes them by the injected fault and retains the raw messages.

The in-process fake world models block visibility and suction. Its motion adapter returns arrival directly. The probe uses the shared stack loop and judge but exercises neither Isaac physics and rendered cameras nor controller transport. Antioch's sole session was occupied by another run. Pause frequencies there, partial-tower teardown, a second park pose and physical re-scattering remain unmeasured.

Before any arm trial, Alastair must verify in an attended test that a fresh read from the stationary pose can recover transient empty frames and that a persistent empty view, tower mismatch or ambiguous robot state pauses for the operator. A read of an empty scene differs from losing the sheet or camera feed, which uses the existing camera-loss path.

Run from the repository root.

```sh
PYTHONPATH=. UV_FROZEN=1 uv run python docs/research/fewer-manual-resets/evaluate.py
PYTHONPATH=. UV_FROZEN=1 uv run python -m doctest docs/research/fewer-manual-resets/evaluate.py
```
