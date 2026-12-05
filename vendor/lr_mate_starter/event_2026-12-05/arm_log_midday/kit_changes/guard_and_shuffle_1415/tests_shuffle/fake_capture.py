"""Test helper: `python -m capture record` with a fake wrist camera (tests_capture/fakes.py FakeCam) in its own
process, so the shuffle's Capture start / stop is tested end to end without hardware.  Robot pose from the host in
the CAPTURE_CONFIG settings file (the pretend controller in the tests).

    python tests_shuffle/fake_capture.py LABEL ROLES
"""
import os
import sys

KIT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, KIT)
sys.path.insert(0, os.path.join(KIT, "tests_capture"))

from capture.record import run_record  # noqa: E402
from fakes import FakeCam  # noqa: E402

label, roles = sys.argv[1], sys.argv[2].split(",")
m = run_record(label, roles, opener=lambda r: FakeCam(fps=10.0, w=320, h=180), robot=True, screens=False)
print("complete" if m.get("complete", True) else "not complete", m.get("folder"))
