"""T1 height step-up after raising TOUCH2's R[13] limit to 500 (5 Dec): straight up over the sheet centre (PR[21] XY)
to 100, 200, 300, 400, 500 mm, then back down to 300 and 100.  Nothing held, vacuum off, no cameras.
Dry run on the pretend controller first, then the REAL run with --deadman-start (5 s countdown).
The arm only moves while the deadman is held (T1): let go at once if an air line, the cable or a camera pole looks close."""
import os, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = sys.executable
PLAN = os.path.join(ROOT, "runs", "realarm", "height_stepup.json")
LOG = os.path.join(ROOT, "runs", "height_stepup_dryrun.txt")

print("=== 1/2 dry run on the pretend controller (nothing moves)")
with open(LOG, "w", encoding="utf-8") as f:
    p = subprocess.run([PY, "-m", "realarm", "dryrun", PLAN], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    f.write(p.stdout + f"\n[exit {p.returncode}]\n")
print(p.stdout)
if p.returncode:
    print(f"\n!! dry run failed (exit {p.returncode}). Nothing was sent to the robot.")
    input("Press Enter to close.")
    sys.exit(p.returncode)
print("\n=== 2/2 REAL run.  Pendant: TOUCH2 running, T1, table clear.  Hold the deadman after the countdown;")
print("    release it or e-stop to stop.  Watch the air lines and the camera poles as the tool goes up.")
rc = subprocess.call([PY, "-m", "realarm", "run", PLAN, "--real", "--deadman-start", "--vacuum", "none"], cwd=ROOT)
with open(LOG, "a", encoding="utf-8") as f:
    f.write(f"[real run exit {rc}]\n")
input("\nFinished. Press Enter to close.")
