"""MES / traceability service with a SQLite database.

Two connections, as on a real line:

* PLC handshake (per station position): check-in at P1 returns the route for
  the serial, every operation result is booked, and the final record at P6
  must be acknowledged before the PLC releases the part ("no record, no
  release"). In the twin the service polls the PLC tags each tick; in
  production it is an OPC UA client of the PLC (see cell/opcua_server.py).
* Device results: the robot (press-fit curves), vision system, screwdriving
  system and EOL tester send their detailed data keyed by the serial.

Every serial gets a full genealogy: station results with timestamps, press
curves, per-screw torque/angle, EOL measurements, reworks and final status.
"""

from __future__ import annotations

import json
import sqlite3
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

OP_LOAD, OP_INSERT, OP_BEARING, OP_SEAL, OP_VISION, OP_SCREW, OP_EOL = 1, 2, 4, 8, 16, 32, 64
ROUTE_FULL = 127
OP_NAMES = {OP_LOAD: "load", OP_INSERT: "insert", OP_BEARING: "bearing", OP_SEAL: "seal",
            OP_VISION: "vision", OP_SCREW: "screw", OP_EOL: "eol"}
STATION_OF_OP = {OP_LOAD: "P1", OP_INSERT: "P2", OP_BEARING: "P2", OP_SEAL: "P2", OP_VISION: "P3",
                 OP_SCREW: "P4", OP_EOL: "P5"}

SCHEMA = """
CREATE TABLE IF NOT EXISTS part (
    serial TEXT PRIMARY KEY, created TEXT, status TEXT, rework_count INTEGER DEFAULT 0,
    first_pass INTEGER, final_dest TEXT, completed TEXT, route INTEGER);
CREATE TABLE IF NOT EXISTS op_result (
    id INTEGER PRIMARY KEY, serial TEXT, station TEXT, op TEXT, code INTEGER, ok INTEGER,
    attempt INTEGER, ts TEXT, t REAL);
CREATE TABLE IF NOT EXISTS device_result (
    id INTEGER PRIMARY KEY, serial TEXT, kind TEXT, code INTEGER, attempt INTEGER, ts TEXT, t REAL, data TEXT);
CREATE TABLE IF NOT EXISTS screw (
    id INTEGER PRIMARY KEY, serial TEXT, attempt INTEGER, hole INTEGER, torque_nm REAL, angle_deg REAL,
    rundown_deg REAL, ok INTEGER, reason TEXT, ts TEXT);
CREATE TABLE IF NOT EXISTS eol (
    id INTEGER PRIMARY KEY, serial TEXT, attempt INTEGER, noload_current_a REAL, ripple_pct REAL,
    backlash_arcmin REAL, temp_rise_c REAL, imbalance_pct REAL, kt_nm_per_a REAL, code INTEGER, ts TEXT);
CREATE TABLE IF NOT EXISTS rework (
    id INTEGER PRIMARY KEY, serial TEXT, fail_code INTEGER, action TEXT, success INTEGER, ts TEXT);
CREATE TABLE IF NOT EXISTS alarm_log (
    id INTEGER PRIMARY KEY, code INTEGER, event TEXT, ts TEXT, t REAL);
CREATE TABLE IF NOT EXISTS state_log (
    id INTEGER PRIMARY KEY, state TEXT, ts TEXT, t REAL);
CREATE INDEX IF NOT EXISTS ix_op_serial ON op_result(serial);
CREATE INDEX IF NOT EXISTS ix_dev_serial ON device_result(serial);
"""


def rework_route(fail_op: int) -> int:
    """Where a reworked part re-enters: robot-station and vision failures are
    repaired on the bench (hand press), so the part is re-inspected and
    finished; a screw failure is re-screwed and re-tested; an EOL failure
    only re-tested."""
    if fail_op in (OP_INSERT, OP_BEARING, OP_SEAL, OP_VISION):
        return OP_VISION | OP_SCREW | OP_EOL
    if fail_op == OP_SCREW:
        return OP_SCREW | OP_EOL
    if fail_op == OP_EOL:
        return OP_EOL
    return ROUTE_FULL & ~OP_LOAD


class MesService:
    def __init__(self, db_path: str | Path = ":memory:", latency_s: float = 0.08):
        self.db_path = str(db_path)
        if self.db_path != ":memory:":
            Path(self.db_path).parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(self.db_path, check_same_thread=False)
        if self.db_path != ":memory:":
            self.db.execute("PRAGMA journal_mode=WAL")
        self.db.executescript(SCHEMA)
        self.latency = latency_s
        self.online = True
        self.t0 = datetime.now(timezone.utc).replace(microsecond=0)
        self._pending: dict[int, float] = {}
        self._hb_t = 0.0
        self.heartbeat = 0
        self._last_alarm: dict[int, bool] = {}
        self._last_state = None
        self.tx_count = 0

    # ------------------------------------------------------------- helpers
    def ts(self, t: float) -> str:
        return (self.t0 + timedelta(seconds=t)).isoformat(timespec="milliseconds")

    def _attempt(self, serial: str) -> int:
        row = self.db.execute("SELECT rework_count FROM part WHERE serial=?", (serial,)).fetchone()
        return (row[0] if row else 0) + 1

    def commit(self) -> None:
        self.db.commit()

    # ------------------------------------------------------------- PLC handshake
    def poll(self, plc, t: float) -> None:
        """Called every tick with the PLC tag interface (read/write by name)."""
        if t - self._hb_t >= 0.5 and self.online:
            self._hb_t = t
            self.heartbeat += 1
            plc.write("Mes_Heartbeat", self.heartbeat)
        req = plc.read("Mes_Req")
        ack = plc.read("Mes_Ack")
        for pos in range(1, 7):
            r = bool(req[pos])
            if r and not ack[pos]:
                if pos not in self._pending:
                    self._pending[pos] = t + self.latency
                elif t >= self._pending[pos] and self.online:
                    route, status = self._transact(plc, pos, t)
                    plc.read("Mes_Route")[pos] = route
                    plc.read("Mes_Status")[pos] = status
                    ack[pos] = True
                    del self._pending[pos]
                    self.tx_count += 1
            elif not r:
                self._pending.pop(pos, None)
                if ack[pos]:
                    ack[pos] = False

    def _transact(self, plc, pos: int, t: float) -> tuple[int, int]:
        typ = int(plc.read("Mes_Type")[pos])
        serial = str(plc.read("Mes_Serial")[pos])
        op = int(plc.read("Mes_Op")[pos])
        res = int(plc.read("Mes_Result")[pos])
        ts = self.ts(t)
        if typ == 1:            # check-in
            row = self.db.execute("SELECT status, rework_count FROM part WHERE serial=?", (serial,)).fetchone()
            if row is None:
                self.db.execute("INSERT INTO part(serial, created, status, rework_count, route) VALUES (?,?,?,?,?)",
                                (serial, ts, "IN_PROCESS", 0, ROUTE_FULL))
                self._book(serial, "P1", OP_LOAD, 0, t)
                return ROUTE_FULL, 0
            status = row[0]
            if status == "REWORKED":
                fail = self.last_failure(serial)
                route = rework_route(fail[0] if fail else 0)
                self.db.execute("UPDATE part SET status='IN_PROCESS', route=? WHERE serial=?", (route, serial))
                self._book(serial, "P1", OP_LOAD, 0, t)
                return route, 0
            if status == "SCRAP":
                return 0, 2
            return 0, 1          # duplicate / already shipped / still in process
        if typ == 2:            # operation result
            self._book(serial, STATION_OF_OP.get(op, f"P{pos}"), op, res, t)
            if res:
                self.db.execute("UPDATE part SET status='NOK_PENDING' WHERE serial=? AND status='IN_PROCESS'",
                                (serial,))
            return 0, 0
        if typ == 3:            # final at P6
            row = self.db.execute("SELECT rework_count FROM part WHERE serial=?", (serial,)).fetchone()
            rc = row[0] if row else 0
            if res == 1:
                self.db.execute("UPDATE part SET status='OK', final_dest='good', completed=?, "
                                "first_pass=COALESCE(first_pass, ?) WHERE serial=?", (ts, 1 if rc == 0 else 0, serial))
            else:
                self.db.execute("UPDATE part SET status='NOK', final_dest='reject', completed=?, "
                                "first_pass=COALESCE(first_pass, 0) WHERE serial=?", (ts, serial))
            self.db.execute("INSERT INTO op_result(serial, station, op, code, ok, attempt, ts, t) VALUES (?,?,?,?,?,?,?,?)",
                            (serial, "P6", "unload_" + ("good" if res == 1 else "reject"), 0, 1, rc + 1, ts, t))
            return 0, 0
        return 0, 1

    def _book(self, serial: str, station: str, op: int, code: int, t: float) -> None:
        self.db.execute("INSERT INTO op_result(serial, station, op, code, ok, attempt, ts, t) VALUES (?,?,?,?,?,?,?,?)",
                        (serial, station, OP_NAMES.get(op, str(op)), code, int(code == 0), self._attempt(serial),
                         self.ts(t), t))

    # ------------------------------------------------------------- devices
    def device_result(self, kind: str, serial: str, data: dict, t: float) -> None:
        att = self._attempt(serial)
        ts = self.ts(t)
        code = int(data.get("code", 0 if data.get("ok", True) else 1))
        self.db.execute("INSERT INTO device_result(serial, kind, code, attempt, ts, t, data) VALUES (?,?,?,?,?,?,?)",
                        (serial, kind, code, att, ts, t, json.dumps(data)))
        if kind == "screws":
            for s in data["screws"]:
                self.db.execute("INSERT INTO screw(serial, attempt, hole, torque_nm, angle_deg, rundown_deg, ok, reason, ts)"
                                " VALUES (?,?,?,?,?,?,?,?,?)",
                                (serial, att, s["hole"], s["torque_nm"], s["angle_deg"], s["rundown_deg"],
                                 int(s["ok"]), s["reason"], ts))
        if kind == "eol":
            self.db.execute("INSERT INTO eol(serial, attempt, noload_current_a, ripple_pct, backlash_arcmin, temp_rise_c,"
                            " imbalance_pct, kt_nm_per_a, code, ts) VALUES (?,?,?,?,?,?,?,?,?,?)",
                            (serial, att, data["noload_current_a"], data["ripple_pct"], data["backlash_arcmin"],
                             data["temp_rise_c"], data["imbalance_pct"], data["kt_nm_per_a"], data["code"], ts))

    def rework(self, serial: str, code: int, action: str, success: bool, t: float) -> None:
        self.db.execute("INSERT INTO rework(serial, fail_code, action, success, ts) VALUES (?,?,?,?,?)",
                        (serial, code, action, int(success), self.ts(t)))
        if success:
            self.db.execute("UPDATE part SET status='REWORKED', rework_count=rework_count+1 WHERE serial=?", (serial,))
        else:
            self.db.execute("UPDATE part SET status='SCRAP' WHERE serial=?", (serial,))

    def last_failure(self, serial: str):
        row = self.db.execute("SELECT op, code FROM op_result WHERE serial=? AND ok=0 ORDER BY id DESC LIMIT 1",
                              (serial,)).fetchone()
        if row is None:
            return None
        inv = {v: k for k, v in OP_NAMES.items()}
        return inv.get(row[0], 0), row[1]

    # ------------------------------------------------------------- logs from the PLC
    def log_alarms(self, codes, active, t: float) -> None:
        for c, a in zip(codes, active):
            if not c:
                continue
            a = bool(a)
            if self._last_alarm.get(c, False) != a:
                self._last_alarm[c] = a
                self.db.execute("INSERT INTO alarm_log(code, event, ts, t) VALUES (?,?,?,?)",
                                (c, "raised" if a else "cleared", self.ts(t), t))

    def log_state(self, state: str, t: float) -> None:
        if state != self._last_state:
            self._last_state = state
            self.db.execute("INSERT INTO state_log(state, ts, t) VALUES (?,?,?)", (state, self.ts(t), t))


# ===================================================================== queries
def genealogy(db: sqlite3.Connection, serial: str) -> dict | None:
    """Everything known about one serial (used by the HMI lookup)."""
    cur = db.execute("SELECT serial, created, status, rework_count, first_pass, final_dest, completed FROM part "
                     "WHERE serial=?", (serial,))
    row = cur.fetchone()
    if row is None:
        return None
    keys = ["serial", "created", "status", "rework_count", "first_pass", "final_dest", "completed"]
    out = dict(zip(keys, row))
    out["operations"] = [dict(zip(["station", "op", "code", "ok", "attempt", "ts"], r)) for r in db.execute(
        "SELECT station, op, code, ok, attempt, ts FROM op_result WHERE serial=? ORDER BY id", (serial,))]
    out["devices"] = [{"kind": k, "code": c, "attempt": a, "ts": ts, "data": json.loads(d)} for k, c, a, ts, d in db.execute(
        "SELECT kind, code, attempt, ts, data FROM device_result WHERE serial=? ORDER BY id", (serial,))]
    out["rework"] = [dict(zip(["fail_code", "action", "success", "ts"], r)) for r in db.execute(
        "SELECT fail_code, action, success, ts FROM rework WHERE serial=? ORDER BY id", (serial,))]
    return out


def recent_parts(db: sqlite3.Connection, n: int = 30) -> list[dict]:
    rows = db.execute("SELECT serial, status, rework_count, first_pass, created, completed FROM part "
                      "ORDER BY rowid DESC LIMIT ?", (n,)).fetchall()
    return [dict(zip(["serial", "status", "rework_count", "first_pass", "created", "completed"], r)) for r in rows]


def nok_pareto(db: sqlite3.Connection) -> list[dict]:
    rows = db.execute("SELECT station, op, code, COUNT(*) FROM op_result WHERE ok=0 GROUP BY station, op, code "
                      "ORDER BY COUNT(*) DESC").fetchall()
    return [dict(zip(["station", "op", "code", "count"], r)) for r in rows]


def db_kpis(db: sqlite3.Connection) -> dict:
    done = db.execute("SELECT COUNT(*), SUM(first_pass) FROM part WHERE first_pass IS NOT NULL").fetchone()
    shipped = db.execute("SELECT COUNT(*) FROM part WHERE status='OK'").fetchone()[0]
    scrap = db.execute("SELECT COUNT(*) FROM part WHERE status='SCRAP'").fetchone()[0]
    n, fp = done[0] or 0, done[1] or 0
    return {"serials_finished_first_pass": n, "first_pass_ok": fp, "fpy": (fp / n) if n else 0.0,
            "ok_total": shipped, "scrap": scrap}


if __name__ == "__main__":   # pragma: no cover
    m = MesService()
    print("schema ok", time.time())
