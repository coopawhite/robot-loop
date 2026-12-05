"""buildloop from the command line (core agent, 5 Dec).

    python -m buildloop "build a wall 4 bricks long" [--mode sim|dry|real] [--servo] [--yes]
    python -m buildloop listen               say what to build (microphone), then confirm by voice or typing
    python -m buildloop practice N           self-training: N small tasks (turn, move, stack 2, unstack, wall 2)
    python -m buildloop evaluate [RUNS]      the fixed test (a tower of 2, 3 times) with the memory frozen
    python -m buildloop look                 cameras only: what bricks are where
    python -m buildloop colour-teach COLOUR  measure a brick colour (buildloop.colour teach)
    python -m buildloop doctor               camera and cell checks, and what the memory has learnt
    python -m buildloop repl                 type (or say) commands: "build a tower 3 high", "what do you see",
                                             "undo last", "knock it down", "practice 5", "evaluate", "stop"

Modes: sim (a pretend cell, no cameras, no robot), dry (real cameras, every plan dry-run on the pretend
controller, nothing moves), real (dry run first, then the real run: T1, Alastair holds the deadman).  The default
is sim when no pole cameras are connected, dry when they are; real only ever with --mode real.
Everything is logged under runs/buildloop/<session>/ (log.txt, steps.jsonl, summary.csv, plans/).
"""
from __future__ import annotations

import argparse
import os
import sys
from typing import Optional

from .memory import Memory, Session

T1_WORDS = ("REAL mode.  Before each brick: pendant in T1, TOUCH2 running, override 10 %.  After the dry run passes "
            "the real run counts down 5 s: HOLD THE DEADMAN to let the arm move; release it or press the e-stop to "
            "stop at once.  The cup parks clear of the cameras after each brick so they can look.")


def cameras_connected() -> bool:
    """True if pole camera A opens and gives a picture (quick; nothing else is touched)."""
    if os.environ.get("BUILDLOOP_NO_CAMERAS"):
        return False
    try:
        from realcam.cameras import grab, open_role
        cap = open_role("A")
        try:
            f = grab(cap, flush=1)
        finally:
            try:
                cap.release()
            except Exception:                  # noqa: BLE001
                pass
        return f is not None
    except Exception:                          # noqa: BLE001
        return False


def make_sim(seed: int = 0, bricks: str = "D2:yellow:2,D7:khaki:2"):
    from .simworld import SimCell
    cell = SimCell(seed=seed)
    kc = []
    for part in bricks.split(","):
        kind, colour, n = (part.split(":") + ["1"])[:3]
        kc += [(kind.strip(), colour.strip())] * int(n)
    cell.scatter(kc, seed=seed)
    return cell


def make_eyes_hands(mode: str, session: Session, servo: bool = False, seed: int = 0, bricks: Optional[str] = None,
                    say=print):
    from .execute import KitHands
    if mode == "sim":
        cell = make_sim(seed, bricks or "D2:yellow:2,D7:khaki:2")
        return cell, KitHands("sim", session=session, sim=cell, say=say)
    from .scene import PoleEyes
    eyes = PoleEyes(session=session.name)
    return eyes, KitHands(mode, session=session, servo=servo, say=say)


def _confirm(mode: str, yes: bool, words: str, ask=input) -> bool:
    if mode == "real":
        print(words)
        print(T1_WORDS)
        ans = ask("Type yes to let the REAL arm do this: ").strip().lower()
        return ans == "yes"
    if yes:
        return True
    return ask("Build it? [y/N] ").strip().lower() in ("y", "yes")


def real_yes(mode: str, what: str, ask=input) -> bool:
    """Real mode: show what will happen and the T1 words, then one typed "yes" (sim / dry: True)."""
    if mode != "real":
        return True
    print(what)
    print(T1_WORDS)
    return ask("Type yes to let the REAL arm do this: ").strip().lower() == "yes"


def _show_scene(sc) -> None:
    if sc is None:
        print("no picture")
        return
    print(f"{len(sc.bricks)} brick(s):")
    for b in sc.bricks:
        print(f"  {b.id:18s} {b.colour:7s} {b.kind:6s} x {b.x:7.1f}  y {b.y:6.1f}  yaw {b.yaw:6.1f}  top {b.top:6.1f}"
              f"  conf {b.conf:.2f}  cams {b.cams}" + (f"  {', '.join(b.flags)}" if b.flags else ""))
    for w in sc.warnings:
        print("  warning:", w)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0].lower() in ("colour-teach", "color-teach"):     # its own options (--images, --dry ...)
        from . import colour
        return int(colour.teach_cli(list(argv[1:])) or 0)
    ap = argparse.ArgumentParser(prog="python -m buildloop", description=__doc__.split("\n\n")[0])
    ap.add_argument("what", nargs="*", help="what to build, or: listen | practice N | evaluate | look | "
                                            "colour-teach COLOUR | doctor | repl")
    ap.add_argument("--mode", choices=("sim", "dry", "real"), default=None)
    ap.add_argument("--servo", action="store_true", help="real mode: camera correction at each hover")
    ap.add_argument("--yes", action="store_true", help="don't ask before building (sim / dry only)")
    ap.add_argument("--attempts", type=int, default=3, help="tries per brick")
    ap.add_argument("--seed", type=int, default=0, help="sim: where the bricks start")
    ap.add_argument("--bricks", default=None, help="sim: e.g. D2:yellow:2,D7:khaki:2")
    ap.add_argument("--session", default=None)
    a = ap.parse_args(argv)
    words = list(a.what)
    cmd = words[0].lower() if words else "repl"
    mode = a.mode or ("dry" if cameras_connected() else "sim")
    if a.mode is None:
        print(f"mode: {mode} ({'pole cameras found' if mode == 'dry' else 'no pole cameras: the pretend cell'})"
              f"; use --mode real for the arm")
    session = Session(name=a.session, say=None)
    session.text(f"python -m buildloop {' '.join(argv)}  (mode {mode})", say=False)
    eyes, hands = make_eyes_hands(mode, session, a.servo, a.seed, a.bricks)
    try:
        return _run(cmd, words, eyes, hands, mode, a, session)
    finally:
        close = getattr(eyes, "close", None)
        if callable(close):
            close()


def _run(cmd, words, eyes, hands, mode, a, session) -> int:
    from . import loop as L
    from . import memory as M
    # the pretend cell learns into its own file: sim corrections must never steer the real arm
    mem = Memory(path=os.path.join(M.ROOT, "memory_sim.json")) if mode == "sim" else Memory()

    if cmd == "look":
        _show_scene(L.look(L.Ctx(eyes, hands, mode=mode, session=session, memory=mem), "look command"))
        return 0
    if cmd == "doctor":
        from .doctor import before_session
        r = before_session(eyes)
        print("cameras and cell:", "OK" if r["ok"] else "NOT OK")
        for p in r["problems"]:
            print("  problem:", p)
        for w in r["warnings"]:
            print("  warning:", w)
        print("  seen:", r.get("summary"))
        print(f"memory version {mem.version}: place {', '.join(f'{k} ({c.dx:+.1f}, {c.dy:+.1f} mm, press +{c.press:.0f})' for k, c in mem.places.items()) or 'nothing learnt yet'}")
        return 0 if r["ok"] else 1
    if cmd == "practice":
        n = int(words[1]) if len(words) > 1 else 5
        r = L.run_practice(eyes, hands, n, mode=mode, memory=mem, session=session, servo=a.servo, seed=a.seed,
                           confirm=lambda w: real_yes(mode, w))
        return 0 if r["ok"] else 1
    if cmd == "evaluate":
        runs = int(words[1]) if len(words) > 1 else 3
        r = L.evaluate_session(eyes, hands, runs, mode=mode, memory=mem, session=session,
                               confirm=lambda w: real_yes(mode, w))
        return 0 if r.get("ok") else 1
    if cmd == "listen":
        from . import voice
        text = voice.listen()
        if not text:
            print("I didn't hear anything.")
            return 1
        print(f"I heard: {text!r}")

        def by_voice(w):
            if mode == "real":
                return _confirm(mode, False, w)
            voice.say(w.splitlines()[0] + ". Shall I build it?")
            import re
            ans = " ".join(re.findall(r"[a-z']+", voice.listen(seconds=3).lower()))
            if re.search(r"\b(no|not|don't|dont|stop|cancel|wait)\b", ans):
                return False
            return bool(re.search(r"\b(yes|yeah|yep|go|do it|build it|ok|okay)\b", ans))
        r = L.run_build(text, eyes, hands, mode=mode, max_attempts_per_step=a.attempts, servo=a.servo, memory=mem,
                        session=session, confirm=by_voice)
        return 0 if r["ok"] else 1
    if cmd == "repl":
        return repl(L, eyes, hands, mode, a, mem, session)
    return _build(L, " ".join(words), eyes, hands, mode, a, mem, session)


def _build(L, text, eyes, hands, mode, a, mem, session, state=None, ask=input) -> int:
    r = L.run_build(text, eyes, hands, mode=mode, max_attempts_per_step=a.attempts, servo=a.servo, memory=mem,
                    session=session, confirm=lambda w: _confirm(mode, a.yes, w, ask=ask))
    if state is not None and r.get("blueprint") is not None:
        state["bp"], state["built"] = r["blueprint"], dict(r.get("built") or {})
    return 0 if r["ok"] else 1


def repl(L, eyes, hands, mode, a, mem, session, read=input) -> int:
    yes = lambda w: real_yes(mode, w, ask=read)          # each moving command asks its own yes (real mode)
    print("buildloop: type what to build, or: what do you see / undo last / knock it down / practice N / "
          "evaluate / listen / stop")
    state = {"bp": None, "built": {}}
    while True:
        try:
            line = read("build> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        low = line.lower().strip(" .!?")
        if not low:
            continue
        if low in ("stop", "quit", "exit", "bye"):
            return 0
        if low == "listen":
            from . import voice
            line = voice.listen() or ""
            print(f"I heard: {line!r}")
            low = line.lower().strip(" .!?")
            if not low:
                continue
        if low in ("what do you see", "look", "what can you see"):
            _show_scene(L.look(L.Ctx(eyes, hands, mode=mode, session=session, memory=mem), "repl: what do you see"))
        elif low in ("undo", "undo last", "undo the last one"):
            if not state["bp"] or not state["built"]:
                print("Nothing built yet.")
                continue
            r = L.unbuild(eyes, hands, state["bp"], state["built"], 1, mode=mode, session=session, confirm=yes)
            state["built"] = r["built"]
        elif low in ("knock it down", "take it down", "clear it", "knock it over"):
            if not state["bp"] or not state["built"]:
                print("Nothing built yet.")
                continue
            r = L.unbuild(eyes, hands, state["bp"], state["built"], None, mode=mode, session=session, confirm=yes)
            state["built"] = r["built"]
        elif low.startswith("practice"):
            n = int(low.split()[1]) if len(low.split()) > 1 and low.split()[1].isdigit() else 5
            L.run_practice(eyes, hands, n, mode=mode, memory=mem, session=session, servo=a.servo, confirm=yes)
        elif low.startswith("evaluate") or low == "test yourself":
            L.evaluate_session(eyes, hands, 3, mode=mode, memory=mem, session=session, confirm=yes)
        else:
            _build(L, line, eyes, hands, mode, a, mem, session, state, ask=read)


if __name__ == "__main__":
    sys.exit(main())
