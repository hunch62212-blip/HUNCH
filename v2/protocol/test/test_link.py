"""Vector test for the generated Python codec, plus wire compatibility with V1 firmware/pi_link/vexlink.py.
Run: python3 protocol/test/test_link.py  (exit 0 = pass). No third-party packages."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "gen"))
import aegis_link as L  # noqa: E402

V1 = os.path.join(HERE, "..", "..", "..", "firmware", "pi_link")
v1 = None
if os.path.isfile(os.path.join(V1, "vexlink.py")):
    sys.path.insert(0, V1)
    import vexlink as v1  # noqa: E402

with open(os.path.join(HERE, "..", "vectors.json")) as fh:
    vec = json.load(fh)

fails = []


def check(cond, what):
    if not cond:
        fails.append(what)


check(L.crc16(bytes(vec["crc_check"]["data"])) == vec["crc_check"]["crc"], "crc check value")
for v in vec["valid"]:
    frame = bytes(v["frame"])
    p = L.StreamParser()
    got = p.feed(frame)
    check(len(got) == 1 and p.errors == 0, f"{v['name']}: parse")
    if got:
        mid, payload = got[0]
        d = L.decode(mid, payload)
        check(d is not None and d[0] == v["name"] and d[1] == v["values"], f"{v['name']}: decode {d}")
    check(L.encode(v["name"], **v["values"]) == frame, f"{v['name']}: encode")
    if v1 is not None:
        check(v1.encode_frame(v["id"], frame[4:-3]) == frame, f"{v['name']}: V1 encode_frame")
for v in vec["invalid"]:
    p = L.StreamParser()
    check(p.feed(bytes(v["frame"])) == [] and p.errors > 0, f"invalid {v['why']} accepted")
s = vec["stream"]
p = L.StreamParser()
got = p.feed(bytes(s["bytes"]))
check([(i, list(b)) for i, b in got] == [(f["id"], f["payload"]) for f in s["frames"]], "stream frames")
check(p.errors == s["errors"], f"stream errors {p.errors} != {s['errors']}")
if v1 is not None:
    check([(i, list(b)) for i, b in v1.FrameParser().feed(bytes(s["bytes"]))] == [(f["id"], f["payload"]) for f in s["frames"]], "V1 stream frames")
try:
    L.encode_frame(1, bytes(L.MAX_LEN + 1))
    check(False, "oversize payload accepted")
except ValueError:
    pass

print(f"{'FAIL' if fails else 'ok'}: {len(vec['valid'])} vectors, {len(fails)} failures" + "".join(f"\n  {f}" for f in fails))
sys.exit(1 if fails else 0)
