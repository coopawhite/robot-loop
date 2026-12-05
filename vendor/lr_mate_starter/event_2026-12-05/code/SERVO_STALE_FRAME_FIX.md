# Servo stale-frame fix (5 Dec 2026)

## The bug
On the real arm, each servo look happened 30-60 ms after the readback. It grabbed 3 cameras with `grab(cap, flush=4)` on captures that stayed open. The Windows driver queue (DirectShow/MSMF) keeps frames while nobody reads, so those grabs returned pictures of the arm BEFORE the move. The measured error therefore lagged one move behind: 7.85 -> 7.61 -> 1.03, then 12.11 -> 12.19 -> refused at 24.3 mm, and the place step oscillated. The cameras were opened lazily at the first look, which is why it0 was right and it1 was stale.

## The fix
- `realcam/cameras.py`
  - `open_cam` now sets `CAP_PROP_BUFFERSIZE=1` where the backend supports it.
  - New `FrameReader`: a background thread that keeps calling `grab()`, so the driver queue stays empty. Each grab is stamped with `time.monotonic()` at its start, and only the grabs someone asked for are decoded with `retrieve()`.
  - New `FreshCams.fresh_frames(after, timeout=1.5)`: returns only pictures from grabs that started at or after `after`. If a camera has nothing fresh before the timeout, it is left out, which counts as not seen. `close()` stops the threads before it releases the cameras.
  - `RotatedCapture` still works, because the readers go through its `grab()`/`retrieve()`.
- `realcam/servo.py`
  - `HoverServo.on_hover(..., arrived=None)` uses only frames taken after `arrived + settle_s`. `settle_s` defaults to 0.25 and `fresh_timeout_s` to 1.5; both can be changed in `tool.json` or passed to the constructor.
  - The default camera path uses `FreshCams`. A new `open_fn(role)` hook lets tests or other code supply the captures.
  - A grabber is called as `grabber(after=t)` if it accepts `after`. Otherwise it is called as `grabber()`, so old test grabbers still work.
  - Each `servo_corrections.jsonl` record now also logs `called_after_arrival_s`, `settle_s`, `look_s` and, for each camera, `frames` (fresh or not, and how long after arrival).
- `realarm/runner.py`
  - The time is recorded right after `link.move()` returns (after the readback) for the hover move and for each correction move.
  - That time is passed as `arrived=` only to hooks that accept it (a named parameter or `**kwargs`). Older hooks with 4 arguments are called exactly as before.
  - Safety limits and gates are unchanged: 1.5 mm, 3 moves, 15 mm per step, 20 mm total, and the refusal.
- `realcam/eyes.py` and `realarm/practice.py`
  - The same stale-frame bug existed in the practice `--servo` path (`RealEyes._frames` used `grab(flush=3)`).
  - `RealEyes` now reads through `FreshCams` and has a new `fresh_frames(after)` method. `default_servo_factory`'s grabber takes `after`, and the wrist camera also goes through `FreshCams`.
  - `ServoHook` passes `arrived` on and gains `close()`.
- `tests/test_servo.py`
  - Three new tests use pretend webcams with a Windows-style driver queue (frames are captured at 30 fps, up to 8 wait in the queue and newer ones are dropped). A move takes 0.5 s, and the cup is 11.9 mm off.
  - (a) The old `grab(flush=4)` path lags: it1 equals it0, and the run is refused at more than 20 mm, as on the real arm.
  - (b) With `FreshCams`, each hover converges in 1 move (the requirement is 2 or fewer), and every frame was taken at least `settle_s` after arrival. A negative control was also run: replacing `FreshCams` with the old grab makes (b) fail with "23.6 mm ... limit 20 mm".
  - (c) A dead camera counts as not seen within the timeout, and a 180-degree rotation is kept.

## Tests
`python tests/test_servo.py && python tests/test_realarm.py && python tests/test_realcam.py && python tests/test_practice.py`

The full output is in `test_output.txt`. Tail:
```
11/11 passed            (test_servo: 8 old + 3 new)
31/31 passed (55 s)     (test_realarm)
12/12 passed            (test_realcam)
8/8 passed in 79 s      (test_practice)
```
These also pass: `test_realcam_watch` 7/7, `test_realcam_process` 2/2, `test_watch` 14/14 and `test_realcam_rotate` 2/2.

## Not verified (needs the real cameras)
- Whether `CAP_PROP_BUFFERSIZE` is honoured by DSHOW/MSMF on the Dell.
- CPU load of 3 threads grabbing continuously. Decoding happens only on request, so it should be low.
- Each look now takes at least about 0.3 s, because it waits for the settle time plus one frame.
- The cameras are still opened at the first look, which took about 8 s this morning. That is unchanged.
