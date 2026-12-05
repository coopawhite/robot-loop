# Capture: data for the team (what to double-click, when)

Everything goes into `runs\capture\DATE_TIME_LABEL\`. Nothing here moves the arm or writes a register; the robot's position is only read from its web page.

| When | Double-click (in `scripts\`) | What happens |
|---|---|---|
| Once, before today's runs | `CAPTURE_TAP_ON.bat` | Every pick run (`RUN_PICKS_T1.bat`, `realarm run --servo`), practice run and `realcam find` records its own cameras into `runs\capture\…_tap-realarm-run\` etc. It never changes what the run sees. Undo: `CAPTURE_TAP_OFF.bat`. |
| Between runs (arm idle, demos, table set-ups) | `CAPTURE_START.bat` | Records all three cameras continuously, plus robot position and screen grabs. No preview window. |
| To end that recording | `CAPTURE_STOP.bat` | The recorder finishes its files and closes within a second or two. It does not stop a robot run. |
| Any time you want a labelled picture | `CAPTURE_SNAPSHOT.bat` (or from a prompt: `CAPTURE_SNAPSHOT.bat empty`) | Full-resolution picture from every camera + screen + robot position. A running recording or tapped run takes it; otherwise it opens the cameras for a second. Pictures are named `empty_cam_a.jpg`, as the perception stream asks (issue 21, section 7). |
| End of the day (or whenever the team wants data) | `CAPTURE_PACK_TODAY.bat` | One zip in `runs\capture\packs\` with today's sessions, REAL run logs, find/locate pictures, practice sessions and `servo_corrections.jsonl`. Open `index.html` in the zip: thumbnails, times and every file. Path and size are printed and saved in `runs\capture\packs\LAST_PACK.txt`. `CAPTURE_PACK_TODAY.bat --no-video` gives a small zip. |

**One program per webcam.** Windows lets only one program open a webcam. Stop `CAPTURE_START` before a pick or practice run; the tap records the run instead.

**Closing windows.** Use `CAPTURE_STOP.bat`. Closing a recorder or run window may lose the last 30 s of video; pictures, indexes, robot and screen logs are saved as they are made.

**In each session folder:** `video\A_000.mp4` … (960×540, 10 fps, 30 s pieces), `stills\A\…jpg` (1920×1080 every 10 s), `snaps\`, `index_A.csv` (one row per frame: times, file, drops), `robot.jsonl`, `screens\`, `calib\` (the calibration in force), `manifest.json`, `events.jsonl`, and `NOTES.txt`. Please write one line in `NOTES.txt` saying what was on the table.

**Disk:** about 20 MB a minute for three cameras (about 1.2 GB an hour) with the default codec. That figure comes from a synthetic stream, so check a real session's `manifest.json` "bytes". The recorder stops by itself below 5 GB free or after 4 hours.

**Check it works:** `.venv\Scripts\python.exe -m capture status` (codec, screen grabs, tap on/off, anything recording). Tests: `.venv\Scripts\python.exe tests_capture\test_capture.py`. Settings: `capture\config.json`.
