"""Web HMI, an OPC UA client of the soft PLC (standard library HTTP server).

    python -m cell.runner                 # PLC + plant + MES + OPC UA server
    python -m hmi.server                  # http://127.0.0.1:8080

The HMI reads every PLC tag over OPC UA (one Read request every 250 ms) and
writes only through the PLC's WriteTag method, which accepts HMI_* tags only.
Plant-side actions in the "Test bench" panel (E-stops, doors, the operator,
fault injection) go to the simulation's SimCommand method: they stand in for
the physical machine and are not part of a production HMI. The traceability
lookup reads the MES SQLite database read-only.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sqlite3
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

from mes.service import genealogy, nok_pareto, recent_parts
from plant.process import LIMITS, NOK_TEXT

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
NS_URI = "urn:actuator-cell-twin:plc"

ALARM_TEXT = {
    1: "E-stop pressed at the operator panel", 2: "E-stop pressed at the rework bench",
    3: "E-stop channel discrepancy: check wiring", 4: "Rear door 1 open", 5: "Rear door 2 open",
    6: "Door switch channel discrepancy", 7: "Light curtain interrupted while robot in tray zone / drawer moving",
    8: "Light curtain OSSD discrepancy", 9: "Laser scanner channel discrepancy", 10: "Safety contactor K1/K2 feedback fault",
    11: "Robot did not confirm safely limited speed", 12: "Robot did not stop on protective stop (SS2)",
    13: "Safety reset required: press the blue Reset button at the cell", 14: "Robot paused: person in protective field",
    15: "Robot at reduced speed: person in warning field", 16: "Light curtain interrupted: drawer held",
    17: "Cell starved: waiting for material", 20: "Main air pressure low", 21: "Start refused: check mode, safety, air, faults, MES",
    22: "MES offline: no heartbeat", 23: "MES not answering a transaction", 24: "Mode change refused: stop the cell first",
    25: "3 consecutive NOK at one operation: check the process", 101: "Drawer did not reach its end position",
    102: "Tray exchange: load a new kitted tray and press Tray loaded", 103: "Robot fault / not ready",
    104: "Robot job timeout", 105: "Robot lost or did not find the part: check the gripper and the tray",
    106: "DMC on the housing not readable", 107: "MES refused the serial",
    201: "Dial lock pin did not retract", 202: "Dial index not completed", 203: "Dial lock pin did not engage",
    204: "Dial drive fault", 205: "Tracking: part on a nest that should be empty, remove it",
    206: "Tracking: part missing from a nest (data removed)", 301: "Vision result timeout", 302: "Vision system not ready",
    401: "Cover magazine empty", 402: "Cover vacuum not reached / cover lost", 403: "Cover placer did not reach position",
    404: "Screwdriving cycle timeout", 405: "Screwdriving system not ready", 501: "EOL fixture clamp timeout",
    502: "EOL connector timeout", 503: "EOL tester result timeout", 504: "EOL tester not ready",
    601: "Unload lift timeout", 602: "Unload slide / diverter timeout", 603: "Unload gripper: no part",
    604: "Unloaded part not seen in its chute", 605: "Reject / rework lane full", 606: "Good outfeed full",
}

ARRAY_TAGS = {"Nest_Serial", "Nest_Route", "Nest_Done", "Nest_Nok", "Nest_FailOp", "Nest_FailCode", "Nest_Rework",
              "Pos_Done", "Pos_Step", "Pos_BusyMs", "Alarm_Code", "Alarm_Class", "Alarm_Active", "Alarm_Unacked",
              "Alarm_RaisedAt_ms", "NokStreak"}


class OpcLink:
    """Background OPC UA client: keeps a cache of all tags, forwards writes."""

    def __init__(self, url: str):
        self.url = url
        self.cache: dict = {}
        self.connected = False
        self.queue: list[tuple] = []
        self.qlock = threading.Lock()
        self.results: list = []
        self.last_ok = 0.0

    def start(self) -> None:
        threading.Thread(target=lambda: asyncio.run(self._main()), daemon=True).start()

    async def _main(self) -> None:
        from asyncua import Client, ua
        while True:
            try:
                async with Client(self.url, timeout=4) as c:
                    idx = await c.get_namespace_index(NS_URI)
                    plc = await c.nodes.objects.get_child([f"{idx}:Cell", f"{idx}:PLC"])
                    children = await plc.get_children()
                    names = [(await n.read_browse_name()).Name for n in children]
                    sim = [c.get_node(f"ns={idx};s=Sim.{k}") for k in ("Scene", "Media", "Caption")]
                    cell = await c.nodes.objects.get_child([f"{idx}:Cell"])
                    self.connected = True
                    media_t = 0.0
                    while True:
                        vals = await c.read_values(children + sim[:1] + sim[2:])
                        snap = dict(zip(names, vals[:len(names)]))
                        snap["_scene"] = json.loads(vals[len(names)] or "{}")
                        snap["_caption"] = vals[len(names) + 1]
                        if time.time() - media_t > 1.0:
                            media_t = time.time()
                            snap["_media"] = json.loads(await sim[1].read_value() or "{}")
                        else:
                            snap["_media"] = self.cache.get("_media", {})
                        self.cache = snap
                        self.last_ok = time.time()
                        with self.qlock:
                            q, self.queue = self.queue, []
                        for kind, a, b in q:
                            if kind == "tag":
                                r = await cell.call_method(ua.NodeId("WriteTag", idx), a, json.dumps(b))
                            else:
                                r = await cell.call_method(ua.NodeId("SimCommand", idx), json.dumps(a))
                            self.results.append(r)
                        await asyncio.sleep(0.25)
            except Exception as e:  # reconnect on any link error
                self.connected = False
                print("OPC UA link:", type(e).__name__, e, flush=True)
                await asyncio.sleep(1.0)

    def write_tag(self, name: str, value) -> None:
        with self.qlock:
            self.queue.append(("tag", name, value))

    def sim(self, cmd: dict) -> None:
        with self.qlock:
            self.queue.append(("sim", cmd, None))


def build_state(link: OpcLink) -> dict:
    s = dict(link.cache)
    s["_connected"] = link.connected and time.time() - link.last_ok < 2.0
    codes, cls = s.get("Alarm_Code", []), s.get("Alarm_Class", [])
    act, unack, at = s.get("Alarm_Active", []), s.get("Alarm_Unacked", []), s.get("Alarm_RaisedAt_ms", [])
    s["_alarms"] = sorted(
        [{"code": c, "cls": k, "text": ALARM_TEXT.get(c, ""), "unacked": u, "at_ms": t}
         for c, k, a, u, t in zip(codes, cls, act, unack, at) if a], key=lambda a: (-a["cls"], -a["at_ms"]))
    return s


def make_handler(link: OpcLink, db_path: str):
    def db() -> sqlite3.Connection:
        return sqlite3.connect(f"file:{db_path}?mode=ro", uri=True, timeout=2)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code: int, body: bytes, ctype: str = "application/json") -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code: int = 200) -> None:
            self._send(code, json.dumps(obj).encode())

        def do_GET(self):
            u = urlparse(self.path)
            path = u.path
            if path in ("/", "/index.html"):
                self._send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif path == "/state":
                self._json(build_state(link))
            elif path == "/meta":
                self._json({"nok_text": NOK_TEXT, "alarm_text": ALARM_TEXT, "limits": LIMITS})
            elif path.startswith("/api/serial/"):
                serial = unquote(path.split("/api/serial/", 1)[1])
                try:
                    with db() as con:
                        g = genealogy(con, serial)
                except sqlite3.Error as e:
                    return self._json({"error": str(e)}, 500)
                self._json(g if g else {"error": "unknown serial"}, 200 if g else 404)
            elif path == "/api/parts":
                n = int(parse_qs(u.query).get("n", ["30"])[0])
                try:
                    with db() as con:
                        self._json({"parts": recent_parts(con, n), "pareto": nok_pareto(con)})
                except sqlite3.Error as e:
                    self._json({"error": str(e)}, 500)
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            try:
                cmd = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                return self._json({"error": "bad json"}, 400)
            if self.path == "/cmd/tag":
                name = str(cmd.get("tag", ""))
                if not name.startswith("HMI_"):
                    return self._json({"error": "HMI may only write HMI_* tags"}, 400)
                link.write_tag(name, cmd.get("value", True))
            elif self.path == "/cmd/sim":
                link.sim(cmd)
            else:
                return self._json({"error": "not found"}, 404)
            self._json({"ok": True})

    return Handler


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--opcua", default="opc.tcp://127.0.0.1:4840/cell/")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--db", default=str(ROOT / "python" / "data" / "traceability.db"))
    args = ap.parse_args()
    link = OpcLink(args.opcua)
    link.start()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(link, args.db))
    print(f"HMI on http://{args.host}:{args.port}  (OPC UA {args.opcua})", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
