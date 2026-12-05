"""Brick runs for Alastair (5 Dec), modelled on tools/run_picks.py: no typing and no Enter per move.

    python tools/run_bricks.py find [--white]            cameras only (read-only): what bricks are where
    python tools/run_bricks.py rotate [DEG] [--servo]    find -> plan: pick the brick nearest the sheet centre, turn
                                                         it DEG degrees (default 90), put it back -> dry run -> REAL run
    python tools/run_bricks.py stack [COUNT] [--servo]   find -> plan: a tower of COUNT bricks (default 2) on the
                                                         brick nearest the sheet centre -> dry run -> REAL run

Starting the rotate / stack file is the approval (as for RUN_PICKS_T1, Alastair 5 Dec 02:12): after a PASSED dry
run of the same plan file, realarm runs it for real with --deadman-start (T1: the arm only moves while the deadman
is held; release it or e-stop to stop) and --vacuum none (TOUCH2 switches the cup itself, R[14]).  If finding,
planning or the dry run fails, nothing is sent to the robot.  Everything up to the real run is also written to
runs/bricks_<mode>_<time>.txt; the real run keeps its own log under runs/realarm/ (it needs the console itself).
"""
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = sys.executable
args = [a for a in sys.argv[1:] if not a.startswith("--")]
flags = [a for a in sys.argv[1:] if a.startswith("--")]
mode = args[0] if args else "find"
if mode not in ("find", "rotate", "stack"):
    sys.exit(f"mode must be find, rotate or stack (got {mode!r})")
os.makedirs(os.path.join(ROOT, "runs"), exist_ok=True)
LOG = os.path.join(ROOT, "runs", f"bricks_{mode}_{time.strftime('%Y%m%d_%H%M%S')}.txt")
PLAN = os.path.join(ROOT, "runs", "realcam", f"brick_{mode}_run.json")
ENV = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONPATH=ROOT)


def log(text):
    print(text, flush=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(text + "\n")


def step(cmd, title):
    """Run one non-interactive step, showing and logging its output.  Stops the whole run if it fails."""
    log(f"\n=== {title}")
    log("    " + " ".join(["python"] + cmd))
    p = subprocess.Popen([PY] + cmd, cwd=ROOT, env=ENV, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, encoding="utf-8", errors="replace")
    for line in p.stdout:
        log(line.rstrip("\n"))
    rc = p.wait()
    if rc:
        log(f"\n!! {title} failed (exit {rc}). Nothing was sent to the robot. Send {LOG} to Claude.")
        sys.exit(rc)


log(f"bricks {mode} {time.strftime('%Y-%m-%d %H:%M:%S')}  ({' '.join(sys.argv[1:])})")
find_extra = ["--white"] if "--white" in flags else []
if mode == "find":
    step(["-m", "realcam", "bricks", "find"] + find_extra, "find the bricks (cameras only, moves nothing)")
    log(f"\nlog: {LOG}")
    sys.exit(0)

step(["-m", "realcam", "bricks", "find"] + find_extra, "1/3 find the bricks (cameras only)")
if mode == "rotate":
    deg = args[1] if len(args) > 1 else "90"
    step(["-m", "realcam", "bricks", "plan", "rotate", "--deg", deg, "--out", PLAN],
         f"2/3 plan: pick the brick nearest the sheet centre, turn it {deg} deg, put it back")
else:
    count = args[1] if len(args) > 1 else "2"
    step(["-m", "realcam", "bricks", "plan", "stack", "--count", count, "--out", PLAN],
         f"2/3 plan: a tower of {count} bricks on the brick nearest the sheet centre")
step(["-m", "realarm", "dryrun", PLAN], "3/3 dry run on the pretend controller")

real = [PY, "-m", "realarm", "run", PLAN, "--real", "--deadman-start", "--vacuum", "none"]
if "--servo" in flags:
    real.append("--servo")
log("\nDry run PASSED.  Pendant: TOUCH2 running, T1, override 10 %.  Hold the deadman after the countdown; "
    "release it or e-stop to stop.")
log("    " + " ".join(["python"] + real[1:]))
rc = subprocess.call(real, cwd=ROOT, env=ENV)          # on the console itself: it must see a real terminal
log(f"\nreal run finished (exit {rc}); its own log is the newest folder in runs/realarm/.  This log: {LOG}")
sys.exit(rc)
