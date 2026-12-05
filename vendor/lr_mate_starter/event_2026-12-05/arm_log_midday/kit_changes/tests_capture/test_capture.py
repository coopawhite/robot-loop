"""capture/: recording without hardware (fake webcams, fake robot, fake screen).

    python tests_capture/test_capture.py        (PASS/FAIL per test, "N/M passed"; about 30 s)
    python -m pytest -q tests_capture           (same tests)

Proves: the tap never blocks or changes the frames a run receives; dropped frames are counted, not hidden; a
STOP file ends a recording with readable video segments and indexes; time stamps are monotonic; the packer's
zip opens and its index lists every file; the tap is off unless switched on.  Nothing opens a camera or talks
to a controller."""
from __future__ import annotations

import csv
import glob
import json
import os
import statistics
import sys
import tempfile
import threading
import time
import traceback
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
TMP = tempfile.mkdtemp(prefix="capture_test_")
os.environ["CAPTURE_ROOT"] = os.path.join(TMP, "runs", "capture")
os.environ["CAPTURE_RUNS"] = os.path.join(TMP, "runs")
os.environ["REALCAM_DIR"] = os.path.join(TMP, "realcam_cfg")
os.environ["REALCAM_RUNS"] = os.path.join(TMP, "runs", "realcam")
os.environ["CAPTURE_TAP"] = "0"

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from capture import settings as S  # noqa: E402
from capture import tap as TAP  # noqa: E402
from capture.session import Session  # noqa: E402
from fakes import FakeCam, frame_id, make_frame  # noqa: E402
from realcam.cameras import FrameReader, FreshCams  # noqa: E402

os.makedirs(os.environ["REALCAM_DIR"], exist_ok=True)
for name, obj in (("cams.json", {"A": {"index": 1}, "B": {"index": 2}, "wrist": {"index": 0}}),
                  ("poses.json", {"A": {"size": [320, 180]}}), ("sheet2robot.json", {"note": "test"}),
                  ("tool.json", {"settle_s": 0.25})):
    with open(os.path.join(os.environ["REALCAM_DIR"], name), "w") as f:
        json.dump(obj, f)


def cfg(**over):
    c = S.load()
    c["video"]["segment_s"] = over.pop("segment_s", 60)
    c["queue_frames"] = over.pop("queue_frames", 48)
    c["stills"]["every_s"] = over.pop("still_every", 1.0)
    c["screens"]["every_s"] = over.pop("screen_every", 0.5)
    c["record"]["min_free_gb"] = 0
    return c


def fake_robot(fail_every=0):
    n = {"k": 0}

    def state():
        n["k"] += 1
        if fail_every and n["k"] % fail_every == 0:
            raise OSError("controller unreachable (test)")
        return [400.0 + n["k"], 0.0, 300.0, 180.0, 0.0, 0.0]

    def regs():
        return {str(k): float(k == 10) for k in range(10, 16)}
    return state, regs


def fake_screen():
    from PIL import Image
    return Image.new("RGB", (800, 450), (20, 40, 60))


def read_index(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def video_frames(path):
    c = cv2.VideoCapture(path)
    n = 0
    while True:
        ok, _ = c.read()
        if not ok:
            break
        n += 1
    c.release()
    return n


# ------------------------------------------------------------------ 1. the tap never blocks or changes frames
def test_tap_never_blocks_or_changes_run_frames():
    c = cfg(queue_frames=2, still_every=0.5)
    s = Session("tap-test-slow", "tap", cfg=c, robot=False, screens=False)
    sink = s.sink("A")
    real_write = sink._write

    def slow_write(item):                      # a disk far too slow for the stream: the queue fills up
        time.sleep(0.3)
        real_write(item)
    sink._write = slow_write
    offer_times = []
    real_offer = sink.offer

    def timed_offer(*a, **k):
        t = time.perf_counter()
        r = real_offer(*a, **k)
        offer_times.append(time.perf_counter() - t)
        return r
    sink.offer = timed_offer

    cam_plain, cam_tap = FakeCam(30), FakeCam(30)
    plain = FrameReader(cam_plain, "A")         # CAPTURE_TAP=0: no tap at all
    tapped = FrameReader(cam_tap, "A", tap=sink)
    assert plain.tap is None and tapped.tap is sink
    lat = {"plain": [], "tap": []}
    for _ in range(25):
        for name, rd, cam in (("plain", plain, cam_plain), ("tap", tapped, cam_tap)):
            after = time.monotonic()
            f, t = rd.frame_after(after, 1.0)
            got = time.monotonic()
            assert f is not None and t >= after, (name, t, after)
            k = frame_id(f)
            assert cam.taken[k] >= after, f"{name}: frame {k} taken before the cut-off"
            keep = f.copy()
            assert np.array_equal(f, make_frame(k, cam.w, cam.h)), f"{name}: frame content changed"
            lat[name].append(got - after)
            if name == "tap":
                time.sleep(0.05)                    # the writer thread works meanwhile: the run's frame stays as it was
                assert np.array_equal(f, keep), "the tap changed a frame the run holds"
        time.sleep(0.02)
    time.sleep(0.5)
    g_plain, g_tap = cam_plain.grabs, cam_tap.grabs
    plain.stop(), tapped.stop()
    s.close()
    rate = g_tap / max(1, g_plain)
    assert rate > 0.9, f"tapped grab loop slowed: {g_tap} vs {g_plain} grabs"
    mp, mt = statistics.mean(lat["plain"]), statistics.mean(lat["tap"])
    assert mt < mp + 1.5 / 30, f"tap made fresh frames later: {mt:.3f} s vs {mp:.3f} s"
    assert max(offer_times) < 0.02 and statistics.median(offer_times) < 0.002, \
        f"offer() blocked: max {max(offer_times) * 1e3:.1f} ms, median {statistics.median(offer_times) * 1e3:.2f} ms"
    assert sink.dropped > 0, "the slow writer should have forced drops"
    print(f"    grabs plain {g_plain} / tapped {g_tap}; fresh-frame latency plain {mp * 1e3:.0f} ms / tapped "
          f"{mt * 1e3:.0f} ms; offer max {max(offer_times) * 1e3:.2f} ms; dropped {sink.dropped}")


# ------------------------------------------------------------------ 2. drops are counted, not hidden
def test_dropped_frames_are_counted():
    c = cfg(queue_frames=1, still_every=0)
    s = Session("drop-test", "tap", cfg=c, robot=False, screens=False, housekeeping=False)
    sink = s.sink("B")
    real_write = sink._write
    sink._write = lambda item: (time.sleep(0.05), real_write(item))
    t = time.monotonic()
    for k in range(200):                      # 200 frames at 1 kHz: far more than a 50 ms writer can take
        sink.offer(make_frame(k, 160, 90), t + k * 0.11)
        time.sleep(0.001)
    s.close()
    m = json.load(open(os.path.join(s.folder, "manifest.json")))
    rows = read_index(os.path.join(s.folder, "index_B.csv"))
    cam = m["cameras"]["B"]
    assert m["complete"] is True
    assert cam["offered"] == 200 == cam["video_frames"] + cam["dropped"], cam
    assert cam["dropped"] > 0 and len(rows) == cam["video_frames"], (cam, len(rows))
    assert int(rows[-1]["dropped_total"]) <= cam["dropped"] and int(rows[-1]["dropped_total"]) > 0
    ev = [json.loads(l) for l in open(os.path.join(s.folder, "events.jsonl"))]
    assert ev[-1]["kind"] == "stop" and ev[-1]["B"] == cam["dropped"]


# ------------------------------------------------------------------ 3+4. STOP file, readable video, monotonic clocks
def test_stop_file_ends_recording_with_readable_video_and_monotonic_index():
    from capture.record import request_stop, run_record
    cams = {r: FakeCam(30, 320, 180) for r in ("A", "B", "wrist")}
    st, rg = fake_robot(fail_every=4)
    res = {}
    th = threading.Thread(target=lambda: res.update(run_record(
        "stoptest", ["A", "B", "wrist", "missing"], minutes=1, opener=lambda r: cams[r] if r in cams else None,
        cfg=cfg(segment_s=1.0, still_every=1.0, screen_every=0.5), say=lambda *a: None,
        state_fn=st, regs_fn=rg, screen_fn=fake_screen)), daemon=True)
    th.start()
    time.sleep(3.0)
    t_stop = time.monotonic()
    request_stop()
    th.join(10)
    assert not th.is_alive(), "recorder did not stop on the STOP file"
    assert time.monotonic() - t_stop < 5.0
    assert res["stop_reason"] == "STOP file" and res["complete"] is True, res.get("stop_reason")
    assert not os.path.exists(S.stop_file()), "STOP file should be cleared"
    folder = res["folder"]
    for f in ("manifest.json", "NOTES.txt", "events.jsonl", "robot.jsonl", "screens.csv",
              "calib/cams.json", "calib/poses.json", "calib/sheet2robot.json", "calib/tool.json",
              "calib/hackathon_cell_limits.json"):
        assert os.path.isfile(os.path.join(folder, f)), f
    lim = json.load(open(os.path.join(folder, "calib", "hackathon_cell_limits.json")))
    assert "limits" in lim
    for r in ("A", "B", "wrist"):
        rows = read_index(os.path.join(folder, f"index_{r}.csv"))
        assert len(rows) >= 20, (r, len(rows))
        tm = [float(x["t_mono"]) for x in rows]
        tw = [float(x["t_wall"]) for x in rows]
        assert all(b > a for a, b in zip(tm, tm[1:])), f"{r}: t_mono not strictly increasing"
        assert all(b > a for a, b in zip(tw, tw[1:])), f"{r}: t_wall not strictly increasing"
        segs = res["cameras"][r]["segments"]
        assert len(segs) >= 2, f"{r}: expected several 1 s segments, got {len(segs)}"
        for seg in segs:
            n_idx = sum(1 for x in rows if x["video_file"] == seg["file"])
            n_vid = video_frames(os.path.join(folder, seg["file"]))
            assert n_vid == n_idx == seg["frames"] and n_vid > 0, (seg, n_vid, n_idx)
        fr = [int(x["video_frame"]) for x in rows if x["video_file"] == segs[0]["file"]]
        assert fr == list(range(len(fr)))
        assert any(x["still_file"] for x in rows)
        still = [x["still_file"] for x in rows if x["still_file"]][0]
        assert cv2.imread(os.path.join(folder, still)).shape == (180, 320, 3)   # full resolution
        v = cv2.VideoCapture(os.path.join(folder, segs[0]["file"]))
        ok, im = v.read()
        v.release()
        assert ok and im.shape == (90, 160, 3)                                   # video at scale 0.5
    rob = [json.loads(l) for l in open(os.path.join(folder, "robot.jsonl"))]
    assert any(x["ok"] for x in rob) and any(not x["ok"] for x in rob), "robot drop-outs should be tolerated and logged"
    tr = [x["t_mono"] for x in rob]
    assert all(b > a for a, b in zip(tr, tr[1:]))
    assert any("regs" in x and x["regs"]["10"] == 1.0 for x in rob)
    assert len(glob.glob(os.path.join(folder, "screens", "*.jpg"))) >= 3
    m = json.load(open(os.path.join(folder, "manifest.json")))
    assert set(m["cameras"]) == {"A", "B", "wrist"} and m["video"]["codec"]
    assert all(c.released for c in cams.values()), "cameras must be released"


# ------------------------------------------------------------------ 5. snapshot request to a running recorder
def test_snapshot_request_reaches_a_running_session():
    from capture.record import snap
    s = Session("snaptest", "record", cfg=cfg(), robot=False, screens=True, screen_fn=fake_screen)
    cams = {r: FakeCam(30, 320, 180) for r in ("A", "B")}
    readers = {r: FrameReader(c, r, tap=s.sink(r)) for r, c in cams.items()}
    time.sleep(1.2)                                # heartbeat written
    r = snap("empty", say=lambda *a: None)
    time.sleep(0.5)
    for rd in readers.values():
        rd.stop()
    s.close()
    assert r["how"] == "request", r
    files = sorted(os.path.relpath(p, s.folder).replace(os.sep, "/")
                   for p in glob.glob(os.path.join(s.folder, "snaps", "*", "*.jpg")))
    assert files == ["snaps/000_empty/empty_cam_a.jpg", "snaps/000_empty/empty_cam_b.jpg"], files
    assert cv2.imread(os.path.join(s.folder, files[0])).shape == (180, 320, 3)
    m = json.load(open(os.path.join(s.folder, "manifest.json")))
    assert m["snapshots"][0]["label"] == "empty" and "screen" in m["snapshots"][0]["files"]


# ------------------------------------------------------------------ 6. the in-process tap (switch, FreshCams, realcam find)
def test_tap_switch_freshcams_and_find_stills():
    import realcam.cameras as RC
    os.environ["CAPTURE_TAP"] = "0"
    assert TAP.sink_for("A") is None and FrameReader(FakeCam(30), "A").tap is None
    os.environ.pop("CAPTURE_TAP")
    assert S.load()["tap"]["enabled"] is False, "capture/config.json must ship with the tap OFF"
    assert TAP.enabled() is False
    os.environ["CAPTURE_TAP"] = "1"
    try:
        TAP._reset_for_tests()
        orig_argv = sys.argv
        sys.argv = [os.path.join(ROOT, "realarm", "__main__.py"), "run", "plan.json", "--real"]
        assert TAP.command_label() == "tap-realarm-run"
        fc = FreshCams({"A": FakeCam(30), "B": FakeCam(30)})
        for _ in range(5):
            frames, info = fc.fresh_frames(time.monotonic(), 1.0)
            assert set(frames) == {"A", "B"} and all(v["fresh"] for v in info.values())
        time.sleep(1.0)
        fc.close()
        orig_open = RC.open_role
        RC.open_role = lambda r, cfg=None: (FakeCam(30, 320, 180), {"index": 0})
        try:
            got = RC.frames_for(["A", "B"])          # realcam find's camera path
        finally:
            RC.open_role = orig_open
        assert set(got) == {"A", "B"}
        sess = TAP.session()
        folder = sess.folder
        TAP.close()
        sys.argv = orig_argv
    finally:
        os.environ["CAPTURE_TAP"] = "0"
    assert os.path.basename(folder).endswith("tap-realarm-run")
    m = json.load(open(os.path.join(folder, "manifest.json")))
    assert m["complete"] and m["mode"] == "tap"
    assert m["cameras"]["A"]["video_frames"] >= 5 and m["cameras"]["B"]["stills"] >= 2   # periodic + find's still
    rows = read_index(os.path.join(folder, "index_A.csv"))
    tm = [float(x["t_mono"]) for x in rows]
    assert all(b > a for a, b in zip(tm, tm[1:]))


# ------------------------------------------------------------------ 7. packer
def test_pack_zip_opens_and_index_lists_every_file():
    from capture.pack import collect, pack
    runs = os.environ["CAPTURE_RUNS"]
    day = time.strftime("%Y%m%d")
    s = Session("packme", "record", cfg=cfg(), robot=False, screens=True, screen_fn=fake_screen)
    rd = FrameReader(FakeCam(30, 320, 180), "A", tap=s.sink("A"))
    time.sleep(1.5)
    rd.stop()
    s.close()
    real = os.path.join(runs, "realarm", f"{day}_120000_real_pick_run")
    dry = os.path.join(runs, "realarm", f"{day}_115900_dryrun_pick_run")
    find = os.path.join(runs, "realcam", f"find_{day}_120500")
    prac = os.path.join(runs, "practice", f"{day}_130000")
    for d in (real, dry, find, prac):
        os.makedirs(d, exist_ok=True)
    open(os.path.join(real, "log.jsonl"), "w").write('{"t": 0, "kind": "start"}\n')
    open(os.path.join(real, ".env"), "w").write("SECRET=1\n")            # must never be packed
    open(os.path.join(dry, "log.jsonl"), "w").write("{}\n")
    cv2.imwrite(os.path.join(find, "A_raw.jpg"), make_frame(3, 320, 180))
    open(os.path.join(find, "find.json"), "w").write("{}")
    open(os.path.join(prac, "summary.json"), "w").write("{}")
    open(os.path.join(runs, "realcam", "servo_corrections.jsonl"), "w").write('{"t": 1}\n')
    items = collect(day)
    r = pack(items)
    assert os.path.isfile(r["zip"]) and r["bytes"] == os.path.getsize(r["zip"])
    with zipfile.ZipFile(r["zip"]) as z:
        assert z.testzip() is None
        names = z.namelist()
        idx = z.read("index.html").decode("utf-8")
        md = z.read("INDEX.md").decode("utf-8")
        listing = json.loads(z.read("pack.json"))
    data = [n for n in names if n not in ("index.html", "INDEX.md", "pack.json")]
    missing = [n for n in data if n not in idx or n not in md]
    assert not missing, missing
    assert sorted(f["name"] for f in listing["files"]) == sorted(data)
    assert not any(n.endswith(".env") for n in names), "a .env file was packed"
    assert not any("dryrun" in n for n in names), "dry runs are left out unless --all-realarm"
    for want in (f"realarm/{os.path.basename(real)}/log.jsonl", f"realcam/find_{day}_120500/A_raw.jpg",
                 f"practice/{day}_130000/summary.json", "realcam/servo_corrections.jsonl",
                 f"capture/{s.name}/manifest.json", f"capture/{s.name}/index_A.csv"):
        assert want in names, want
    assert any(n.startswith(f"capture/{s.name}/video/") for n in names)
    assert idx.count("data:image/jpeg;base64,") >= 3, "thumbnails missing"
    assert os.path.isfile(os.path.join(S.capture_root(), "packs", "LAST_PACK.txt"))


def test_robot_link_is_read_only():
    """capture never calls anything but state() and the NUMREG read; no write method appears in its code."""
    src = "".join(open(p, encoding="utf-8").read() for p in glob.glob(os.path.join(ROOT, "capture", "*.py")))
    for bad in ("_write_reg", "move_linear", "set_vacuum", "ComSet", "halt(", ".servo("):
        assert bad not in src, bad


def test_launchers_and_tap_switch():
    import shutil
    from capture.__main__ import main
    for n in ("CAPTURE_START", "CAPTURE_STOP", "CAPTURE_SNAPSHOT", "CAPTURE_PACK_TODAY", "CAPTURE_TAP_ON",
              "CAPTURE_TAP_OFF"):
        b = open(os.path.join(ROOT, "scripts", n + ".bat"), "rb").read()
        b.decode("ascii")
        assert b.count(b"\r\n") == b.count(b"\n") > 0, n
        assert b'cd /d "%~dp0.."' in b and b".venv\\Scripts\\python.exe -m capture" in b, n
    p = os.path.join(TMP, "cfg_copy.json")
    shutil.copy(os.path.join(ROOT, "capture", "config.json"), p)
    os.environ["CAPTURE_CONFIG"] = p
    os.environ.pop("CAPTURE_TAP", None)
    try:
        main(["tap", "on"])
        assert TAP.enabled() and json.load(open(p))["video"]["fps"] == 10
        main(["tap", "off"])
        assert not TAP.enabled()
    finally:
        os.environ.pop("CAPTURE_CONFIG")
        os.environ["CAPTURE_TAP"] = "0"


TESTS = [test_launchers_and_tap_switch, test_tap_never_blocks_or_changes_run_frames, test_dropped_frames_are_counted,
         test_stop_file_ends_recording_with_readable_video_and_monotonic_index,
         test_snapshot_request_reaches_a_running_session, test_tap_switch_freshcams_and_find_stills,
         test_pack_zip_opens_and_index_lists_every_file, test_robot_link_is_read_only]


if __name__ == "__main__":
    ok = 0
    for t in TESTS:
        t0 = time.time()
        try:
            t()
            ok += 1
            print(f"PASS  {t.__name__}  ({time.time() - t0:.1f} s)")
        except Exception:                          # noqa: BLE001
            print(f"FAIL  {t.__name__}")
            traceback.print_exc()
    print(f"{ok}/{len(TESTS)} passed")
    sys.exit(0 if ok == len(TESTS) else 1)
