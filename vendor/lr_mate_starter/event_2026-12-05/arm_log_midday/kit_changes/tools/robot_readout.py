"""Read-only robot read-out for Claude: position, registers, PR[21], active frames, tool 1, override, joints, alarms.
Only HTTP GETs of the controller's own pages; changes nothing.  Writes runs/robot_readout.txt."""
import http.client, os, re, time, urllib.parse
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "runs", "robot_readout.txt")
PAGES = [("curpos", "/KCL/show curpos"),
         ("tool number", "/KCL/show var $MNUTOOLNUM[1]"), ("user frame number", "/KCL/show var $MNUFRAMENUM[1]"),
         ("tool 1", "/KCL/show var $MNUTOOL[1,1]"), ("tool 2", "/KCL/show var $MNUTOOL[1,2]"),
         ("override", "/KCL/show var $MCR.$GENOVERRIDE"), ("step mode", "/KCL/show var $SSR.$SINGLESTEP"),
         ("joints", "/KCL/show var $SCR_GRP[1].$MCH_ANG"), ("tasks", "/KCL/show tasks"),
         ("NUMREG", "/MD/NUMREG.VA"), ("POSREG", "/MD/POSREG.VA"), ("active alarms", "/MD/ERRACT.LS"),
         ("alarm history", "/MD/ERRALL.LS")]


def get(path):
    c = http.client.HTTPConnection("192.168.1.10", 80, timeout=8)
    c.request("GET", urllib.parse.quote(path, safe="/$[],."))
    return c.getresponse().read().decode("latin-1", "replace")


def body(txt):
    m = re.findall(r"<(?:PRE|XMP)[^>]*>(.*?)</(?:PRE|XMP)>", txt, re.S | re.I)
    return (m[-1] if m else re.sub(r"<[^>]+>", " ", txt)).strip()


lines = [f"robot read-out {time.strftime('%Y-%m-%d %H:%M:%S')}"]
for name, path in PAGES:
    try:
        b = body(get(path))
        if name == "NUMREG":
            b = "\n".join(l for l in b.splitlines() if re.search(r"\[(1[0-9]|20)\]", l))
        if name == "POSREG":
            m = re.search(r"\[1,\s*20\].*?(?=\[1,\s*22\])", b, re.S)
            b = m.group(0) if m else b[:600]
        if name == "alarm history":
            b = "\n".join(b.splitlines()[:25])
        lines.append(f"=== {name}  ({path})\n{b[:2500]}")
    except Exception as e:          # noqa: BLE001
        lines.append(f"=== {name}  FAILED: {type(e).__name__}: {e}")
with open(OUT, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")
print("\n".join(lines[:3]))
print("saved", OUT)
