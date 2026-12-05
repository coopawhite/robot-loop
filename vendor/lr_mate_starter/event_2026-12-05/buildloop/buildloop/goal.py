"""What to build: turn a typed or spoken request into a Goal (buildloop/types.py).

    from buildloop import goal
    g = goal.parse("build a wall 4 bricks long")        # Goal(shape="wall", length=4, ...)
    print(goal.describe(g))                             # "Building a wall 4 bricks long, one course, ..."

The parser is plain rules (no internet, no model): it copes with casual phrasing and numbers said as words
("make a tower four high", "4 brick tower, khaki on the bottom", "two courses high", "stack bond").
When it cannot tell what was meant it raises ParseError, whose message is a plain sentence to say back
("I can build a tower, a wall, an arch, a house or a row. Which one?").

Optional language model: parse(text, llm=fn) where fn(prompt: str) -> str.  It is asked ONLY when the rules
fail, must answer with JSON matching Goal, and the answer is checked strictly (shape one of SHAPES, numbers
whole 1..8, ...); anything else is refused with ParseError.  openai_llm() gives such a function when
OPENAI_API_KEY is set (else None).  Nothing in this module moves the robot.
"""
from __future__ import annotations

import json
import os
import re
from typing import Callable, Dict, List, Optional, Tuple

from .types import SHAPES, Goal

MAX_N = 8                                   # biggest length / height the parser accepts (ints 1..8)
ASK = "I can build a tower, a wall, an arch, a house or a row. Which one?"


class ParseError(Exception):
    """The request could not be understood.  str(e) is a plain sentence to say back to the person."""


# ----------------------------------------------------------------------------- words
_NUM_WORDS = {"zero": 0, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8,
              "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "twenty": 20, "thirty": 30, "forty": 40,
              "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90, "hundred": 100,
              "couple of": 2, "a couple": 2, "a pair of": 2, "pair of": 2, "single": 1, "double": 2,
              "triple": 3, "a dozen": 12, "dozen": 12, "forty five": 45}
_UNIT_AFTER = r"(?=\s*(?:-\s*)?(?:bricks?|blocks?|courses?|high|tall|long|wide|layers?|levels?|rows?|storeys?|" \
              r"stories|floors?|by|x|deep|pieces?|degrees?|more|across|\d))"
COLOURS = ("yellow", "khaki", "tan", "beige", "white", "red", "blue", "green", "orange", "black", "grey", "gray",
           "brown", "pink", "purple")
_KIND_WORDS = [  # (pattern, kind)
    (r"\bd(\d)(?:_end)?\b", None),                    # explicit kind code, handled separately
    (r"\b(?:tall|big|large|heavy|double[- ]height|thick)\s+(?:ones?|bricks?|blocks?)\b", "D7"),
    (r"\b(?:short|flat|small|thin|normal|standard|low|plain|light|regular)\s+(?:ones?|bricks?|blocks?)\b", "D2"),
    (r"\b2\s*(?:x|by)\s*3\s+(?:bricks?|blocks?|ones?)\b", "D1"),
    (r"\bcaps?\b|\b2\s*(?:x|by)\s*2\s+(?:bricks?|blocks?|ones?)\b", "D4"),
    (r"\bround arch(?: piece)?\b|\barch piece\b|\bcurved arch\b", "D3"),
]
_DIRS = ("left", "right", "forward", "back", "towards", "away")


def _norm(text: str) -> str:
    t = " " + (text or "").lower().replace("’", "'").replace("°", " degrees ") + " "
    t = t.replace("center", "centre").replace("color", "colour")
    t = re.sub(r"[!?;:\"()]", " ", t)
    t = re.sub(r"(?<=\d),(?=\d{3}\b)", "", t)                    # 1,000
    t = re.sub(r"(?<=[a-z])-(?=[a-z])", " ", t)                  # four-high, take-apart
    t = re.sub(r"(?<=\d)-(?=[a-z])", " ", t)                     # 4-brick
    t = re.sub(r"(?<=[a-z])-(?=\d)", " ", t)
    # callsign at the start ("robot, build a wall")
    t = re.sub(r"^\s*(?:hey\s+|ok(?:ay)?\s+)?(?:robot|robert)\s*[,.]?\s+(?=\w)", " ", t)
    t = " " + re.sub(r"\s+", " ", t).strip(" .,") + " "
    for w, n in sorted(_NUM_WORDS.items(), key=lambda kv: -len(kv[0])):
        t = re.sub(r"(?<![\w])" + re.escape(w) + r"(?![\w])", f" {n} ", t)
    # "one" only when it is a count ("one course", "one brick"), not "the yellow one"
    t = re.sub(r"\b(?:one|a single|just one)\b" + _UNIT_AFTER, " 1 ", t)
    t = re.sub(r"\b(?:a|an)\b(?=\s+(?:brick|block|course|layer|level|storey)\b(?!s))", " 1 ", t)
    t = re.sub(r"(\d+)\s+(\d+)(?=\s*(?:bricks?|courses?|high|tall|long))",
               lambda m: str(int(m.group(1)) + int(m.group(2))) if int(m.group(1)) % 10 == 0 and
               int(m.group(2)) < 10 else m.group(0), t)          # "twenty two" -> 22
    return " " + re.sub(r"\s+", " ", t).strip() + " "


def _ints(pat: str, t: str) -> List[int]:
    return [int(m.group(1)) for m in re.finditer(pat, t)]


def _check_n(n: int, what: str) -> int:
    if n < 1:
        raise ParseError(f"A {what} of {n} does not make sense. Say a number from 1 to {MAX_N}.")
    if n > MAX_N:
        raise ParseError(f"That is more than I can do: you asked for {n}, and {MAX_N} is the most for the {what}.")
    return n


# ----------------------------------------------------------------------------- the rules
_SHAPE_RULES: List[Tuple[str, str]] = [
    ("unstack", r"\b(?:knock (?:it |them |that |the \w+ )?(?:down|over)|take (?:it|them|that|the \w+|everything) "
                r"(?:apart|down)|take apart|pull (?:it |them )?(?:apart|down)|unstack|de-?stack|dismantle|"
                r"demolish|tear (?:it |that )?down|break (?:it |that )?(?:up|down)|un ?build|undo (?:it|the build)|"
                r"clear (?:it|the stack) away|flatten)\b"),
    ("figure", r"\b(?:build|make|assemble|put together|stack up|do)\s+(?:the|a|my|our|your|that)?\s*"
               r"(?:little |small |toy |lego |mini )?(?:robot|robot figure|figure|minifig|man|guy|person|"
               r"robot man|robot guy)\b(?!\s+arm)|\brobot figure\b|\bminifig(?:ure)?\b"),
    ("rotate", r"\b(?:rotate|turn|spin|twist|swivel|flip)\b"),
    ("move", r"\b(?:move|slide|shift|push|nudge|shuffle|drag)\b|\bput (?:the|that|it)\b.*\b(?:to the|over to)\b"),
    ("house", r"\b(?:house|hut|cabin|shed|cottage|kennel|garage|little home)\b"),
    ("arch", r"\b(?:arch|archway|doorway|gateway|gate|bridge|portal)\b"),
    ("wall", r"\b(?:wall|fence|barrier|stack bond|running bond|stretcher bond)\b"),
    ("row", r"\b(?:row|line|side by side|lay (?:them )?out|in a line|end to end|path)\b"),
    ("tower", r"\b(?:tower|stack|pile|column|pillar|chimney|totem|skyscraper|stack (?:them|it|everything) up)\b"),
]


def _shape(t: str) -> Optional[str]:
    for shape, pat in _SHAPE_RULES:
        if re.search(pat, t):
            if shape == "row" and re.search(r"\bin a row\b", t) and re.search(r"\b(?:wall|tower|house|arch)\b", t):
                continue
            return shape
    if re.search(r"\b\d+\s*(?:bricks?\s+)?(?:high|tall)\b", t):
        return "tower"
    if re.search(r"\b\d+\s*(?:bricks?\s+)?long\b", t):
        return "wall"
    return None


def _colours(t: str) -> Tuple[Tuple[str, ...], Optional[str]]:
    found = []
    for m in re.finditer(r"\b(" + "|".join(COLOURS) + r")\b", t):
        c = "grey" if m.group(1) == "gray" else m.group(1)
        if c not in found:
            found.append(c)
    where = None
    if found:
        c0 = found[0]
        if re.search(rf"\b{c0}\b[\w ]{{0,20}}\b(?:on|at|for|along|as) the (?:bottom|base|foot)\b|"
                     rf"\b(?:bottom|base|first|lowest)(?: one| brick| course| layer| row| level)? (?:is |in |as )?"
                     rf"(?:a )?{c0}\b|\b{c0} (?:base|bottom)\b", t):
            where = "bottom"
        elif re.search(rf"\b{c0}\b[\w ]{{0,20}}\b(?:on|at) (?:the )?top\b|\btop(?: one| brick| course| layer)? "
                       rf"(?:is |in |as )?(?:a )?{c0}\b", t):
            where = "top"
    return tuple(found), where


def _kinds(t: str) -> Tuple[str, ...]:
    out = []
    for m in re.finditer(r"\b(d\d|e\d)(_end)?\b", t):
        k = m.group(1).upper() + (m.group(2) or "")
        if k not in out:
            out.append(k)
    for pat, kind in _KIND_WORDS[1:]:
        if re.search(pat, t) and kind not in out:
            out.append(kind)
    return tuple(out)


def _origin(t: str, shape: str) -> str:
    if re.search(r"\bbase ?plate\b|\bon the (?:grey |white )?plate\b|\bstud ?plate\b", t):
        return "baseplate"
    if shape in ("rotate", "move", "unstack"):
        return "centre"
    m = re.search(r"\bon the sheet at (-?\d+(?:\.\d+)?)\s*(?:,|and|\s)\s*(-?\d+(?:\.\d+)?)\b", t)
    if m:
        return f"sheet {float(m.group(1)):g},{float(m.group(2)):g}"
    m = re.search(r"\b(?:at|to)\s+(?:x\s*)?(-?\d+(?:\.\d+)?)\s*(?:,|and|\s)\s*(?:y\s*)?(-?\d+(?:\.\d+)?)\b"
                  r"(?!\s*(?:bricks?|courses?|high|long|degrees?))", t)
    if m:
        return f"here {float(m.group(1)):g},{float(m.group(2)):g}"
    return "centre"


def _degrees(t: str) -> float:
    d = None
    m = re.search(r"(-?\d+(?:\.\d+)?)\s*(?:degrees?|deg|degs)\b", t)
    if m:
        d = float(m.group(1))
    elif re.search(r"\bhalf (?:a )?turn\b|\b(?:turn|spin|flip|rotate) (?:it |that |the \w+ (?:brick |one )?)?"
                   r"(?:a)?round\b|\bupside\b|\bthe other way\b|\bback to front\b", t):
        d = 180.0
    elif re.search(r"\bquarter (?:of a )?turn\b|\bsideways\b|\bcrosswise\b|\bright angle\b|\bat right angles\b", t):
        d = 90.0
    if d is None:
        d = 90.0
    if re.search(r"\b(?:anti ?clockwise|counter ?clockwise|to the left|left)\b", t):
        d = abs(d)
    elif re.search(r"\bclockwise\b|\bto the right\b|\bright\b(?! angle)", t):
        d = -abs(d)
    return d


def _move(t: str) -> Dict[str, object]:
    ex: Dict[str, object] = {}
    m = re.search(r"(\d+(?:\.\d+)?)\s*(mm|millimetres?|millimeters?|cm|centimetres?|centimeters?|studs?|bricks?)\b", t)
    if m:
        v = float(m.group(1))
        u = m.group(2)
        ex["distance_mm"] = v * (10.0 if u.startswith("c") else 32.0 if u.startswith("stud") else
                                 128.0 if u.startswith("brick") else 1.0)
    if re.search(r"\b(?:to|into|back to) the (?:centre|middle)\b|\bto the sheet centre\b", t):
        ex["to_centre"] = True
        return dict(ex, distance_mm=ex.get("distance_mm", 100.0))
    for pat, d in ((r"\bleft\b", "left"), (r"\bright\b", "right"),
                   (r"\btowards? (?:the )?robot\b|\bcloser to (?:the )?robot\b", "towards"),
                   (r"\baway from (?:the )?robot\b|\bfurther from (?:the )?robot\b", "away"),
                   (r"\b(?:forward|forwards|towards me|closer to me|down the page|nearer)\b", "forward"),
                   (r"\b(?:back|backwards|away from me|up the page|further away)\b", "back")):
        if re.search(pat, t):
            ex["direction"] = d
            break
    m = re.search(r"\b(?:to|at)\s+(?:x\s*)?(-?\d+(?:\.\d+)?)\s*(?:,|and|\s)\s*(?:y\s*)?(-?\d+(?:\.\d+)?)\b", t)
    if m and "direction" not in ex:
        ex["to_xy"] = (float(m.group(1)), float(m.group(2)))
    if m and "direction" in ex:
        pass
    if "direction" not in ex and "to_xy" not in ex:
        if re.search(r"\b(?:centre|middle)\b", t):
            ex["to_centre"] = True
        else:
            raise ParseError("Where should I move it? Say left, right, towards the robot, away from the robot, "
                             "or to the middle.")
    ex.setdefault("distance_mm", 100.0)
    return ex


def _target(t: str, colours, kinds) -> str:
    words = []
    if colours:
        words.append(colours[0])
    if kinds:
        words.append({"D7": "tall", "D2": "short"}.get(kinds[0], kinds[0]))
    return " ".join(words + ["brick"])


def _numbers(t: str, shape: str) -> Tuple[Optional[int], Optional[int], bool]:
    """(length, height, any number said) from the words."""
    length = height = None
    t = re.sub(r"\b(?:at|to)\s+(?:x\s*)?-?\d+(?:\.\d+)?\s*(?:,|and|\s)\s*(?:y\s*)?-?\d+(?:\.\d+)?\b", " ", t)
    t = re.sub(r"-?\d+(?:\.\d+)?\s*(?:degrees?|deg|mm|cm|millimetres?|centimetres?)\b", " ", t)
    m = re.search(r"\b(\d+)\s*(?:bricks?\s+)?(?:x|by|times)\s*(\d+)\b", t)
    if m:
        length, height = int(m.group(1)), int(m.group(2))
    hs = _ints(r"\b(\d+)\s*(?:bricks?\s+|blocks?\s+)?(?:high|tall|courses?|layers?|levels?|storeys?|stories|floors?)"
               r"\b(?!\s+(?:long|wide|bricks?|blocks?|ones?|pieces?))", t)
    hs += _ints(r"\b(?:height|courses|layers|levels) of (\d+)\b", t)
    if hs:
        height = hs[0]
    ls = _ints(r"\b(\d+)\s*(?:bricks?\s+|blocks?\s+)?(?:long|wide|across|in a row|in a line|end to end)\b", t)
    ls += _ints(r"\b(?:length|row|line|wall|fence) of (\d+)\b", t)
    if ls:
        length = ls[0]
    said = bool(hs or ls or m)
    if (shape in ("tower",) and height is None) or (shape in ("wall", "row") and length is None):
        bare = _ints(r"\b(\d+)\s*(?:bricks?|blocks?|pieces?)\b", t) + _ints(r"\b(?:of|with)\s+(\d+)\b", t)
        bare += _ints(r"\b(\d+)\s+(?:\w+\s+)?(?:tower|stack|pile|wall|row|line|fence)\b", t)
        if not bare and shape == "tower":
            bare = _ints(r"\b(\d+)\b(?!\s*(?:degrees?|mm|cm|,|and\s+\d))", t)
        if bare:
            said = True
            if shape == "tower":
                height = bare[0]
            else:
                length = bare[0]
    return length, height, said


# ----------------------------------------------------------------------------- parse
def parse(text: str, llm: Optional[Callable[[str], str]] = None) -> Goal:
    """A Goal from the words, or ParseError (str(e) is a sentence to say back)."""
    raw = (text or "").strip()
    if not raw:
        raise ParseError("I did not hear anything. " + ASK)
    try:
        return _parse_rules(raw)
    except ParseError as e:
        if llm is None:
            raise
        first = e
    try:
        g = _parse_llm(raw, llm)
    except ParseError:
        raise first
    return g


def _parse_rules(raw: str) -> Goal:
    t = _norm(raw)
    colours, where = _colours(t)
    # "put the yellow brick on (top of) the khaki one": a tower of two, the second colour at the bottom
    m = re.search(r"\b(?:put|place|stack|set|pop)\s+(?:the |a )?(" + "|".join(COLOURS) + r")\b[\w ]{0,15}?\s+"
                  r"(?:on|onto)\s+(?:top of\s+)?(?:the |a )?(" + "|".join(COLOURS) + r")\b", t)
    if m and m.group(1) != m.group(2):
        return Goal("tower", height=2, colours=(m.group(2), m.group(1)), kinds=_kinds(t), origin=_origin(t, "tower"),
                    text=raw, extras={"two_named": True})
    shape = _shape(t)
    if shape is None:
        raise ParseError(ASK)
    kinds = _kinds(t)
    extras: Dict[str, object] = {}
    if where:
        extras["colour_at"] = where
    length, height, said = _numbers(t, shape)
    bond = "stack" if re.search(r"\bstack(?:ed)? ?bond(?:ed)?\b|\bstraight bond\b|\bin columns\b|\bno overlap\b", t) \
        else "running"
    on_existing = bool(re.search(r"\b(?:add|another|extend|also)\b|\bon top of (?:it|that|them|what|the (?!base ?plate))|"
                                 r"\bonto (?:it|that|the (?!base ?plate))\b|\bon (?:it|that|there)\b|\bnext to (?:it|that)\b", t))
    yaw = 0.0
    origin = _origin(t, shape)

    if shape in ("tower", "wall", "row", "house", "arch", "figure"):
        m = re.search(r"\b(?:turned|rotated|angled|at an angle of|facing|at)\s+(-?\d+(?:\.\d+)?)\s*degrees?\b", t)
        if m:
            yaw = float(m.group(1))
        elif re.search(r"\b(?:sideways|crosswise|across the sheet)\b", t):
            yaw = 90.0
        if not -180.0 <= yaw <= 180.0:
            raise ParseError("Give the angle between -180 and 180 degrees.")

    if shape == "tower":
        if re.search(r"\bstack (?:them|it|everything|those|these|all)\b|\ball (?:of )?(?:the|them|my)?\s*bricks\b|"
                     r"\b(?:them|everything) all\b|\bas (?:high|tall) as (?:you|it) can\b", t) and height is None:
            extras["all"] = True
        height = _check_n(height or 2, "tower height")
        g = Goal("tower", length=1, height=height, colours=colours, kinds=kinds, origin=origin, yaw=yaw,
                 on_existing=on_existing, text=raw, extras=extras)
    elif shape == "wall":
        g = Goal("wall", length=_check_n(length or 4, "wall length"), height=_check_n(height or 1, "wall height"),
                 colours=colours, kinds=kinds, origin=origin, yaw=yaw, on_existing=on_existing, bond=bond, text=raw,
                 extras=extras)
    elif shape == "row":
        g = Goal("row", length=_check_n(length or 3, "row length"), height=1, colours=colours, kinds=kinds,
                 origin=origin, yaw=yaw, on_existing=on_existing, text=raw, extras=extras)
    elif shape == "arch":
        g = Goal("arch", length=1, height=_check_n(height or 1, "pillar height"), colours=colours, kinds=kinds,
                 origin=origin, yaw=yaw, on_existing=on_existing, text=raw, extras=extras)
    elif shape == "house":
        if re.search(r"\b(?:no|without a?|skip the) roof\b", t):
            extras["roof"] = False
        elif re.search(r"\broof\b|\blid\b", t):
            extras["roof"] = True
        if re.search(r"\b(?:no|without a?) door\b", t):
            extras["door"] = False
        if re.search(r"\b(?:big|large|bigger)\b", t) and length is None:
            length = 3
        g = Goal("house", length=_check_n(length or 2, "house size"), height=_check_n(height or 2, "house height"),
                 colours=colours, kinds=kinds, origin=origin, yaw=yaw, on_existing=on_existing, text=raw,
                 extras=extras)
    elif shape == "rotate":
        extras["deg"] = _degrees(t)
        extras["target"] = _target(t, colours, kinds)
        g = Goal("rotate", colours=colours[:1], kinds=kinds[:1], origin="centre", text=raw, extras=extras)
    elif shape == "move":
        extras.update(_move(t))
        extras["target"] = _target(t, colours, kinds)
        g = Goal("move", colours=colours[:1], kinds=kinds[:1], origin="centre", text=raw, extras=extras)
    elif shape == "unstack":
        g = Goal("unstack", origin="centre", text=raw, colours=colours, kinds=kinds, extras=extras)
    elif shape == "figure":
        g = Goal("figure", height=3, colours=colours, kinds=("E1", "E2", "E3"), origin=origin, yaw=yaw,
                 on_existing=on_existing, text=raw, extras=extras)
    else:                                                       # pragma: no cover
        raise ParseError(ASK)
    return g


# ----------------------------------------------------------------------------- the optional language model
_LLM_KEYS = {"shape", "length", "height", "colours", "kinds", "origin", "yaw", "on_existing", "bond", "extras"}
_ORIGIN_RE = re.compile(r"^(?:centre|baseplate|here -?\d+(?:\.\d+)?,-?\d+(?:\.\d+)?|"
                        r"sheet -?\d+(?:\.\d+)?,-?\d+(?:\.\d+)?)$")


def llm_prompt(text: str) -> str:
    return ("You turn a request to a robot arm that builds with toy bricks into JSON. Answer with ONE JSON object "
            "and nothing else, with these keys: "
            f"shape (one of {', '.join(SHAPES)}), length (whole number 1-{MAX_N}, bricks along a wall or row), "
            f"height (whole number 1-{MAX_N}, courses), colours (list of colour words, bottom first, [] for any), "
            "kinds (list like [\"D7\", \"D2\"]; D2 = normal 2x4 brick, D7 = tall 2x4 brick; [] for any), "
            "origin (\"centre\" or \"baseplate\"), yaw (degrees, 0 unless asked), on_existing (true if adding to "
            "what is already built), bond (\"running\" or \"stack\"), extras (object; for rotate {\"deg\": number}, "
            "for move {\"direction\": \"left\"|\"right\"|\"towards\"|\"away\", \"distance_mm\": number}). "
            f"Request: {json.dumps(text)}")


def _parse_llm(raw: str, llm: Callable[[str], str]) -> Goal:
    try:
        ans = llm(llm_prompt(raw))
    except Exception:
        raise ParseError(ASK)
    return goal_from_json(ans, raw)


def goal_from_json(ans, raw: str = "") -> Goal:
    """A Goal from a language model's JSON answer, checked strictly (ParseError if anything is off)."""
    if isinstance(ans, (bytes, bytearray)):
        ans = ans.decode("utf-8", "replace")
    if isinstance(ans, str):
        m = re.search(r"\{.*\}", ans, re.S)
        if not m:
            raise ParseError(ASK)
        try:
            d = json.loads(m.group(0))
        except Exception:
            raise ParseError(ASK)
    else:
        d = ans
    if not isinstance(d, dict) or set(d) - _LLM_KEYS or "shape" not in d:
        raise ParseError(ASK)
    shape = d["shape"]
    if shape not in SHAPES or shape == "custom":
        raise ParseError(ASK)

    def whole(k, default):
        v = d.get(k, default)
        if isinstance(v, bool) or not isinstance(v, int) or not 1 <= v <= MAX_N:
            raise ParseError(ASK)
        return v

    def words(k, pat):
        v = d.get(k, [])
        if not isinstance(v, list) or len(v) > MAX_N or not all(isinstance(s, str) and re.fullmatch(pat, s)
                                                                 for s in v):
            raise ParseError(ASK)
        return tuple(v)

    length, height = whole("length", 1), whole("height", 1)
    colours = tuple(c.lower() for c in words("colours", r"[A-Za-z]{2,12}"))
    kinds = tuple(k.upper() if not k.endswith("_end") else k[:-4].upper() + "_end"
                  for k in words("kinds", r"[DdEe]\d(?:_end)?"))
    origin = d.get("origin", "centre")
    if not isinstance(origin, str) or not _ORIGIN_RE.match(origin):
        raise ParseError(ASK)
    yaw = d.get("yaw", 0.0)
    if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not -180 <= yaw <= 180:
        raise ParseError(ASK)
    on = d.get("on_existing", False)
    bond = d.get("bond", "running")
    if not isinstance(on, bool) or bond not in ("running", "stack"):
        raise ParseError(ASK)
    ex = d.get("extras", {}) or {}
    if not isinstance(ex, dict) or len(ex) > 8:
        raise ParseError(ASK)
    clean: Dict[str, object] = {}
    for k, v in ex.items():
        if not isinstance(k, str) or not re.fullmatch(r"[a-z_]{1,20}", k):
            raise ParseError(ASK)
        if isinstance(v, bool) or isinstance(v, (int, float)):
            if isinstance(v, (int, float)) and not isinstance(v, bool) and abs(v) > 1000:
                raise ParseError(ASK)
            clean[k] = v
        elif isinstance(v, str) and len(v) <= 40:
            clean[k] = v
        else:
            raise ParseError(ASK)
    if shape == "rotate":
        clean.setdefault("deg", 90.0)
        if abs(float(clean["deg"])) > 360:
            raise ParseError(ASK)
    if shape == "move" and clean.get("direction") not in _DIRS:
        raise ParseError("Where should I move it? Say left, right, towards the robot or away from the robot.")
    if shape in ("rotate", "move"):
        clean.setdefault("target", _target("", colours, kinds))
        clean.setdefault("distance_mm", 100.0) if shape == "move" else None
    clean["from_llm"] = True
    return Goal(shape, length=length, height=height, colours=colours, kinds=kinds, origin=origin, yaw=float(yaw),
                on_existing=on, bond=bond, text=raw, extras=clean)


def openai_llm() -> Optional[Callable[[str], str]]:
    """A callable(prompt) -> str using OpenAI's chat API (urllib only, 15 s timeout), or None when
    OPENAI_API_KEY is not set.  The key is read when called and never stored or printed.
    Model: BUILDLOOP_LLM_MODEL (default gpt-6.1-terra); base URL: OPENAI_BASE_URL (default api.openai.com)."""
    if not os.environ.get("OPENAI_API_KEY"):
        return None

    def ask(prompt: str) -> str:
        import urllib.request
        key = os.environ.get("OPENAI_API_KEY", "")
        base = os.environ.get("OPENAI_BASE_URL", "https://api.openai.com/v1").rstrip("/")
        body = json.dumps({"model": os.environ.get("BUILDLOOP_LLM_MODEL", "gpt-6.1-terra"),
                           "messages": [{"role": "user", "content": prompt}],
                           "response_format": {"type": "json_object"}}).encode("utf-8")
        req = urllib.request.Request(base + "/chat/completions", data=body, method="POST",
                                     headers={"Content-Type": "application/json", "Authorization": f"Bearer {key}"})
        with urllib.request.urlopen(req, timeout=15) as r:
            d = json.loads(r.read().decode("utf-8"))
        return d["choices"][0]["message"]["content"]

    return ask


# ----------------------------------------------------------------------------- saying it back
_SAY_N = {1: "one", 2: "two", 3: "three", 4: "four", 5: "five", 6: "six", 7: "seven", 8: "eight"}


def _n(n: int) -> str:
    return _SAY_N.get(int(n), str(n))


def _where(g: Goal) -> str:
    o = g.origin or "centre"
    if o == "baseplate":
        s = "on the baseplate"
    elif o.startswith("here"):
        x, y = o.split(None, 1)[1].split(",")
        s = f"at robot x {float(x):g}, y {float(y):g}"
    elif o.startswith("sheet"):
        x, y = o.split(None, 1)[1].split(",")
        s = f"at {float(x):g}, {float(y):g} on the sheet"
    else:
        s = "at the sheet centre"
    if g.on_existing and g.shape not in ("rotate", "move", "unstack"):
        s = "next to or on top of what is already there"
    if abs(g.yaw) > 0.05:
        s += f", turned {g.yaw:g} degrees"
    return s


def _colour_words(g: Goal) -> str:
    if not g.colours:
        return ""
    at = g.extras.get("colour_at")
    if at == "bottom":
        return f", {g.colours[0]} on the bottom"
    if at == "top":
        return f", {g.colours[0]} on top"
    if len(g.colours) == 1:
        return f", all {g.colours[0]}"
    return ", " + " then ".join(g.colours) + " from the bottom up"


def describe(goal: Goal) -> str:
    """One plain sentence to read back before building."""
    g = goal
    cw = _colour_words(g)
    kw = ""
    if g.kinds and g.shape not in ("figure",):
        names = {"D2": "short bricks", "D7": "tall bricks", "D1": "2x3 bricks", "D4": "caps", "D3": "the round arch"}
        kw = ", using " + " and ".join(names.get(k, k) for k in g.kinds)
    if g.shape == "tower":
        if g.extras.get("all"):
            return f"Stacking the bricks I can see into one tower{cw}{kw}, {_where(g)}."
        return f"Building a tower {g.height} brick{'s' if g.height != 1 else ''} high{cw}{kw}, {_where(g)}."
    if g.shape == "wall":
        courses = f"{_n(g.height)} course{'s' if g.height != 1 else ''}"
        bond = "stack bond" if g.bond == "stack" else "running bond"
        return f"Building a wall {g.length} brick{'s' if g.length != 1 else ''} long, {courses}, {bond}{cw}{kw}, " \
               f"{_where(g)}."
    if g.shape == "row":
        col = f" {g.colours[0]}" if len(g.colours) == 1 and not g.extras.get("colour_at") else ""
        rest = cw if not col else ""
        return f"Laying a row of {g.length}{col} brick{'s' if g.length != 1 else ''}{rest}{kw}, {_where(g)}."
    if g.shape == "arch":
        what = "Adding an arch" if g.on_existing else "Building an arch"
        return f"{what}: two pillars {_n(g.height)} brick{'s' if g.height != 1 else ''} high with a brick across " \
               f"the top{cw}{kw}, {_where(g)}."
    if g.shape == "house":
        door = "with a door" if g.extras.get("door", True) else "with no door"
        roof = " and caps on the corners for a roof" if g.extras.get("roof") else ""
        return f"Building a house {_n(g.length)} bricks wide, {_n(g.height)} course{'s' if g.height != 1 else ''} " \
               f"high, {door}{roof}{cw}{kw}, {_where(g)}."
    if g.shape == "rotate":
        d = float(g.extras.get("deg", 90.0))
        way = "anticlockwise" if d >= 0 else "clockwise"
        return f"Turning the {g.extras.get('target', 'brick')} {abs(d):g} degrees {way}, in the same spot."
    if g.shape == "move":
        if g.extras.get("to_centre"):
            return f"Moving the {g.extras.get('target', 'brick')} to the sheet centre."
        if g.extras.get("to_xy"):
            x, y = g.extras["to_xy"]
            return f"Moving the {g.extras.get('target', 'brick')} to robot x {x:g}, y {y:g}."
        d = g.extras.get("direction", "left")
        dirw = {"left": "to the left", "right": "to the right", "forward": "towards you", "back": "away from you",
                "towards": "towards the robot", "away": "away from the robot"}.get(str(d), str(d))
        return f"Moving the {g.extras.get('target', 'brick')} {float(g.extras.get('distance_mm', 100)):g} mm {dirw}."
    if g.shape == "unstack":
        return "Taking it apart: each stacked brick goes down on the sheet, top one first."
    if g.shape == "figure":
        return f"Building the little robot: legs, then body, then head, {_where(g)}."
    return f"Building {g.shape}, {_where(g)}."
