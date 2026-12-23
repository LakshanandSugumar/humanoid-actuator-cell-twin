"""Fault-recovery campaign: every fault the bench can inject, at random points
of the cycle, in one continuous production run per seed.

    python -m tools.recovery_campaign --seeds 1 2 3 4 5 6   # writes docs/results/recovery_campaign.json
    python -m tools.recovery_campaign --table                # markdown table from that file

For each fault the script measures what the machine is responsible for:

* detection: time from the fault to the cell reacting (ABORTED, or SUSPENDED
  with an alarm), and whether the alarm code names the cause;
* restart: time from the operator's Start to the next finished part;
* collateral: parts sent to reject or rework in the window after the fault
  (process defects are off, so these are caused by the fault or are the
  rare natural press-fit force reject), and whether
  traceability stayed complete (every unloaded part has its final record,
  no serial unloaded twice, every part shipped good has a passing result
  for every operation on its route).

The operator's part (walk-up and diagnosis, repair) is not measured: it is
taken from stated assumptions to turn the measured part into an MTTR
estimate.
"""

from __future__ import annotations

import argparse
import json
import random
import statistics
from multiprocessing import Pool
from pathlib import Path

from cell.virtual_cell import VirtualCell
from plant.model import PlantConfig
from plant.process import DefectRates

ROOT = Path(__file__).resolve().parents[2]

# name: (inject, repair, expected alarm codes, operator repair time assumption s)
def _set(attr, val):
    return lambda c: setattr(c.plant, attr, val)


def _inj(name, val=True):
    return lambda c: c.plant.inject(name, val)


def _mes(val):
    def f(c):
        c.mes.online = val
    return f


def _hand(c):
    c.plant.hand_in_curtain = 2.0      # an operator reaches into the tray opening for 2 s


FAULTS = {
    "vacuum_leak":        (_inj("vacuum_leak"), _inj("vacuum_leak", False), (402,), 180),
    "dial_pin_stuck":     (_inj("dial_pin_stuck"), _inj("dial_pin_stuck", False), (201,), 300),
    "cover_lift_stuck":   (_inj("cover_lift_stuck"), _inj("cover_lift_stuck", False), (403,), 300),
    "unload_z_stuck":     (_inj("unload_z_stuck"), _inj("unload_z_stuck", False), (601,), 300),
    "camera_offline":     (_inj("camera_offline"), _inj("camera_offline", False), (302,), 120),
    "nutrunner_offline":  (_inj("nutrunner_offline"), _inj("nutrunner_offline", False), (404, 405), 120),
    "eol_offline":        (_inj("eol_offline"), _inj("eol_offline", False), (503, 504), 120),
    "robot_drop":         (_inj("robot_drop"), lambda c: None, (105,), 60),
    "dmc_noread":         (_inj("dmc_noread"), lambda c: None, None, 0),
    "cover_mag_empty":    (_inj("cover_mag_empty"), _inj("cover_mag_empty", False), (401,), 60),
    "seal_feeder_empty":  (_inj("seal_feeder_empty"), _inj("seal_feeder_empty", False), None, 60),
    "downstream_stopped": (_inj("downstream_stopped"), _inj("downstream_stopped", False), None, 0),
    "air_low":            (_inj("air_low"), _inj("air_low", False), (20,), 120),
    "mes_offline":        (_mes(False), _mes(True), (22,), 120),
    "estop_pressed":      (_set("estop1", True), _set("estop1", False), (1,), 30),
    "door_opened":        (_set("door1_open", True), _set("door1_open", False), (4,), 30),
    "hand_in_tray_opening": (_hand, lambda c: None, (7, 16), 0),
}

WAIT_FAULTS = {"seal_feeder_empty", "downstream_stopped"}
# a single DMC no-read must be absorbed by the PLC's automatic second read: no stop
ABSORB_FAULTS = {"dmc_noread"}
# person in warning field, drawer held by the curtain, starved, tray exchange: normal operation
INFO = {15, 16, 17, 102}
OPERATOR_RESPONSE_S = 60.0     # walk-up and diagnosis, assumed mean
SETTLE_S = 150                 # production between faults


def _total(c) -> int:
    return int(c.tag("TotalCount"))


def _recover(c) -> None:
    if c.tag("Safety_ResetNeeded"):
        c.press("reset")
        c.run(0.5)
    c.hmi("HMI_Cmd_Reset")
    c.run(0.5)
    if c.state in ("STOPPED", "ABORTED"):
        c.start()


def run_seed(seed: int) -> list[dict]:
    rng = random.Random(seed)
    c = VirtualCell(PlantConfig(seed=seed, rates=DefectRates().scaled(0.0)))
    c.power_up()
    c.start()
    c.run(180)
    order = list(FAULTS)
    rng.shuffle(order)
    events = []
    for name in order:
        inject, repair, expect, _ = FAULTS[name]
        # inject while the cell is producing with nothing pending, anywhere in the 18 s cycle
        c.run(120, until=lambda: c.state == "EXECUTE" and not (set(c.alarms()) - INFO))
        c.run(rng.uniform(0.0, 18.0))
        # an information message counts as the reaction when it is the expected one
        # (a hand in the tray opening with no hazard behind it only holds the drawer)
        info = INFO - set(expect or ())
        before = set(c.alarms()) | info
        nok0 = c.mes.db.execute("SELECT COUNT(*) FROM part WHERE first_pass = 0").fetchone()[0]
        t0 = c.t
        state0 = c.state
        inject(c)
        if name in ABSORB_FAULTS:
            consumed = c.run(120, until=lambda: not c.plant.faults.get(name))
            c.run(5.0)
            absorbed = consumed and c.state in ("EXECUTE", "SUSPENDED") and 106 not in c.alarms()
            events.append({"seed": seed, "fault": name, "t_inject": round(t0, 2), "state_before": state0,
                           "reacted": False, "absorbed": bool(absorbed), "detect_s": None, "state": c.state,
                           "first_out": int(c.tag("ActiveFaultCode")), "alarms": sorted(set(c.alarms()) - info),
                           "code_expected": None, "code_ok": None, "recovered": bool(absorbed), "reset_tries": 0,
                           "restart_to_next_part_s": None, "parts_nok_caused": 0, "state_after": c.state})
            if not absorbed:
                _recover(c)
            c.run(SETTLE_S)
            continue
        # a reaction is a stop or a new alarm; for a material shortage or a blocked
        # outfeed the right reaction is SUSPENDED (starved / blocked, information only)
        ok_states = ("ABORTED", "STOPPED") + (("SUSPENDED",) if name in WAIT_FAULTS else ())
        # a stopped downstream line blocks the cell only once the outfeed buffer is full
        reacted = c.run(300 if name in WAIT_FAULTS else 120, until=lambda: c.state in ok_states
                        or bool(set(c.alarms()) - before))
        det = round(c.t - t0, 2) if reacted else None
        c.run(1.0)                                    # let the state machine settle
        alarms = sorted(set(c.alarms()) - info)
        first = int(c.tag("ActiveFaultCode"))
        state_hit = c.state
        c.run(2)
        repair(c)
        c.run(1)
        restart_at = c.t
        n0 = _total(c)
        _recover(c)
        recovered = c.run(120, until=lambda: _total(c) > n0)
        tries = 1
        if not recovered:                              # operator tries the procedure once more
            _recover(c)
            tries = 2
            recovered = c.run(120, until=lambda: _total(c) > n0)
        restart_s = round(c.t - restart_at, 2) if recovered else None
        c.run(SETTLE_S)
        nok1 = c.mes.db.execute("SELECT COUNT(*) FROM part WHERE first_pass = 0").fetchone()[0]
        events.append({
            "seed": seed, "fault": name, "t_inject": round(t0, 2), "state_before": state0, "reacted": reacted,
            "detect_s": det, "state": state_hit, "first_out": first, "alarms": alarms,
            "code_expected": list(expect) if expect else None,
            "code_ok": (first in expect or any(a in expect for a in alarms)) if (expect and reacted) else None,
            "recovered": bool(recovered), "reset_tries": tries, "restart_to_next_part_s": restart_s,
            "parts_nok_caused": int(nok1 - nok0), "state_after": c.state,
        })
    events.append({"seed": seed, "integrity": integrity(c), "total": _total(c), "sim_s": round(c.t, 1)})
    return events


def integrity(c) -> dict:
    """Traceability after the whole run. A reworked part legitimately has a
    failed operation and two unload records (reject, then good); what must
    never happen is a part shipped good twice, or shipped good with a failed
    operation that no successful rework record covers."""
    db = c.mes.db
    c.mes.commit()
    unload = db.execute("SELECT COUNT(*) FROM op_result WHERE op LIKE 'unload_%'").fetchone()[0]
    good_twice = [s for s, n in db.execute(
        "SELECT serial, COUNT(*) FROM op_result WHERE op = 'unload_good' GROUP BY serial") if n > 1]
    uncovered = []
    for (s,) in db.execute("SELECT serial FROM part WHERE final_dest = 'good'").fetchall():
        failed = db.execute("SELECT op, MAX(t) FROM op_result WHERE serial = ? GROUP BY op HAVING MAX(ok) = 0",
                            (s,)).fetchall()
        if failed and not db.execute("SELECT 1 FROM rework WHERE serial = ? AND success = 1", (s,)).fetchone():
            uncovered.append((s, [f[0] for f in failed]))
    reworked = db.execute("SELECT COUNT(DISTINCT serial) FROM rework WHERE success = 1").fetchone()[0]
    return {"unload_records": unload, "plc_total": _total(c), "records_match_plc": unload == _total(c),
            "serials_shipped_good_twice": good_twice, "good_with_uncovered_failed_op": uncovered,
            "reworked_and_shipped": reworked}


def summarise(events: list[dict]) -> dict:
    by = {}
    for e in events:
        if "fault" not in e:
            continue
        by.setdefault(e["fault"], []).append(e)
    rows = {}
    for f, es in by.items():
        det = [e["detect_s"] for e in es if e["detect_s"] is not None]
        rs = [e["restart_to_next_part_s"] for e in es if e["restart_to_next_part_s"] is not None]
        repair_s = FAULTS[f][3]
        rows[f] = {
            "trials": len(es),
            "reacted": sum(e["reacted"] for e in es),
            "absorbed_without_stop": sum(1 for e in es if e.get("absorbed")),
            "detect_s_median": round(statistics.median(det), 2) if det else None,
            "detect_s_max": max(det) if det else None,
            "code_ok": sum(1 for e in es if e["code_ok"]), "code_checked": sum(1 for e in es if e["code_ok"] is not None),
            "codes_seen": sorted({a for e in es for a in e["alarms"]}),
            "recovered_first_try": sum(1 for e in es if e["recovered"] and e["reset_tries"] == 1),
            "recovered": sum(e["recovered"] for e in es),
            "restart_to_next_part_s_median": round(statistics.median(rs), 1) if rs else None,
            "restart_to_next_part_s_max": max(rs) if rs else None,
            "parts_nok_caused": sum(e["parts_nok_caused"] for e in es),
            "assumed_operator_s": OPERATOR_RESPONSE_S + repair_s if det else None,
            "mttr_estimate_s": round(OPERATOR_RESPONSE_S + repair_s + statistics.median(rs), 0)
            if (rs and det) else None,
        }
    return rows


def markdown(out: dict) -> str:
    """The results table for docs/06_fault_recovery.md, straight from the JSON."""
    lines = ["| Fault | Reacted | Detect median / max (s) | Alarm names the cause | Recovered (1st try) "
             "| Restart to next part median / max (s) | Parts NOK | MTTR estimate (s) |",
             "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for f, r in sorted(out["summary"].items(), key=lambda kv: (kv[1]["detect_s_median"] is None,
                                                                 kv[1]["detect_s_median"] or 0)):
        det = f"{r['detect_s_median']} / {r['detect_s_max']}" if r["detect_s_median"] is not None else "-"
        if r.get("absorbed_without_stop"):
            lines.append(f"| {f} | retried, no stop {r['absorbed_without_stop']}/{r['trials']} | - | n/a | - | - | "
                         f"{r['parts_nok_caused']} | 0 |")
            continue
        code = f"{r['code_ok']}/{r['code_checked']}" if r["code_checked"] else "n/a"
        rs = (f"{r['restart_to_next_part_s_median']} / {r['restart_to_next_part_s_max']}"
              if r["restart_to_next_part_s_median"] is not None else "-")
        mttr = f"{r['mttr_estimate_s']:.0f}" if r["mttr_estimate_s"] is not None else "-"
        lines.append(f"| {f} | {r['reacted']}/{r['trials']} | {det} | {code} | {r['recovered']}/{r['trials']} "
                     f"({r['recovered_first_try']}) | {rs} | {r['parts_nok_caused']} | {mttr} |")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "results" / "recovery_campaign.json")
    ap.add_argument("--table", action="store_true", help="print the markdown table from an existing --out file")
    a = ap.parse_args()
    if a.table:
        print(markdown(json.loads(a.out.read_text())))
        return
    with Pool(min(a.jobs, len(a.seeds))) as pool:
        per_seed = pool.map(run_seed, a.seeds)
    events = [e for s in per_seed for e in s]
    out = {"conditions": {"seeds": a.seeds, "process_defects": "injected defects off; natural part variation stays on",
                          "fault_at": "uniform over one 18 s cycle, after 150 s of production",
                          "operator_response_s_assumed": OPERATOR_RESPONSE_S,
                          "repair_s_assumed": {k: v[3] for k, v in FAULTS.items()}},
           "summary": summarise(events), "events": events}
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(out, indent=1) + "\n")
    for f, r in out["summary"].items():
        print(f"{f:22s} reacted {r['reacted']}/{r['trials']} det {r['detect_s_median']} s codes {r['codes_seen']} "
              f"recovered {r['recovered']}/{r['trials']} (1st try {r['recovered_first_try']}) "
              f"restart {r['restart_to_next_part_s_median']} s nok {r['parts_nok_caused']}")
    for e in events:
        if "integrity" in e:
            print("seed", e["seed"], e["integrity"])
    print("wrote", a.out)


if __name__ == "__main__":
    main()
