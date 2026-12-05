**DRAFT for Alastair to OK before anything is posted to issue #21.** (Hand-written; `build_answers.py` does not touch this file.)

## 4. Stale frames

Short answer: yes, `vendor/lr_mate_starter/event_2026-12-05/code/SERVO_STALE_FRAME_FIX.md` describes the fix as it runs in the robot_lab kit today, and its code is the version to copy. The `realcam/cameras.py` and `realcam/servo.py` inside the vendored `robot_lab_code_2026-12-05.tar.xz` are byte-for-byte the same as the copy of the kit checked for this answer on 5 Dec. Alastair to confirm nothing changed on the Dell after that copy was taken.

What the issue's one-line summary leaves out, all from that code:

- **"Taken 0.25 s after arrival" is measured from the grab's START, not the exposure.** Each grab is stamped with `time.monotonic()` when it starts, and a frame is used only if its grab started at or after `arrived + settle_s`. The picture can be up to about one frame period older than that stamp (more if the driver still holds a frame); the 0.25 s settle is meant to cover it.
- **"Arrived" is when the laptop got the controller's readback**, that is, `time.monotonic()` right after `link.move()` returns in `realarm/runner.py` (for the hover move and for each correction move), not the moment the arm physically stopped. That makes the cut-off later than the physical arrival, so it errs on the safe side.
- **The reader thread only decodes on request.** It keeps calling `grab()` so the Windows driver queue stays empty, and calls `retrieve()` only for grabs someone asked for, so an idle camera costs little.
- **A camera with nothing fresh within `fresh_timeout_s` (1.5 s) is left out** and counts as not seen. It never falls back to an old picture.
- `settle_s` (0.25) and `fresh_timeout_s` (1.5) can be changed in `realcam/tool.json`; the kit's `tool.json` does not set them, so the defaults apply.
- `open_cam` also asks for `CAP_PROP_BUFFERSIZE=1`, MJPG, 1920x1080, autofocus off and **focus 0**. The buffer setting has not been confirmed to work with DSHOW or MSMF on the Dell.
- The fresh-frame path is used by the camera servo (`realcam/servo.py`) and the practice `--servo` eyes (`realcam/eyes.py`, `realarm/practice.py`). One-off looks with the arm still, such as `python -m realcam find`, still use the plain `grab(cap, n)` on a freshly opened camera.

Differences from the repo's `Camera` today (`robot_loop/adapters/robot/body.py`), which is what needs to change:

- `Camera.read()` reads 3 frames in a row with no thread. That is the same pattern that went stale on the arm this morning.
- It opens with the default backend (no DSHOW), sets no MJPG and no buffer size, and uses `FOCUS = 20`. The kit uses focus 0 (see section 3).

Small error in the note: it points to `test_output.txt`, but the file in that folder is `servo_fix_test_output.txt`.

The note's "Not verified" list still stands: whether the Dell's drivers honour the buffer size, the CPU load of three grabbing threads, each look taking at least about 0.3 s, and the first camera open taking about 8 s.
