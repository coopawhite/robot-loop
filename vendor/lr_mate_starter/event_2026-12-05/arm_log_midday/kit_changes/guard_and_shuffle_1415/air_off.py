"""Switch the cup's air off without moving: RO[3] (suction) and RO[2] (blow-off) OFF through the controller's KCL web
page, then read the I/O state back.  No motion, no registers.  Writes runs/air_off.txt."""
import http.client, os, re, time, urllib.parse
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "runs", "air_off.txt")
HOST = "192.168.1.10"


def get(cmd):
    c = http.client.HTTPConnection(HOST, 80, timeout=8)
    c.request("GET", "/KCL/" + urllib.parse.quote(cmd, safe="[]=,."))
    return c.getresponse().read().decode("latin-1", "replace")


def text(html):
    m = re.findall(r"<(?:PRE|XMP)[^>]*>(.*?)</(?:PRE|XMP)>", html, re.S | re.I)
    return (m[-1] if m else re.sub(r"<[^>]+>", " ", html)).strip()


def ro_state():
    c = http.client.HTTPConnection(HOST, 80, timeout=8)
    c.request("GET", "/MD/IOSTATE.DG")
    b = c.getresponse().read().decode("latin-1", "replace")
    return {int(n): v for n, v in re.findall(r"RO\[\s*(\d+)\]\s+(ON|OFF)", b)}


lines = [f"air off {time.strftime('%Y-%m-%d %H:%M:%S')}", f"before: RO[2] {ro_state().get(2)}, RO[3] {ro_state().get(3)}"]
for n in (3, 2):
    for cmd in (f"SET PORT RDO[{n}] = 0", f"SET PORT RDO[{n}]=0", f"SET PORT RDO[{n}] = OFF"):
        if ro_state().get(n) == "OFF" and n == 2:
            break
        lines.append(f"> {cmd}\n{text(get(cmd))[:400]}")
        if ro_state().get(n) == "OFF":
            break
st = ro_state()
lines.append(f"after: RO[2] {st.get(2)}, RO[3] {st.get(3)}")
lines.append("AIR OFF" if st.get(2) == "OFF" and st.get(3) == "OFF" else
             "!! not off: switch RO[3] off on the pendant (MENU > I/O > Robot, cursor on RO[3], F5 OFF)")
os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")
print("\n".join(lines))
