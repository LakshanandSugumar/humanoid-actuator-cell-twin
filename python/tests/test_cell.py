"""End-to-end commissioning tests: PLC program + plant + MES in lockstep.

Each test is a line of the commissioning sheet (docs/04_commissioning.md)."""

import pytest

from cell.virtual_cell import VirtualCell
from mes.service import genealogy
from plant.model import PlantConfig
from plant.process import DefectRates


def serials_done(cell):
    return [r[0] for r in cell.mes.db.execute("SELECT serial FROM part WHERE status='OK'")]


# ------------------------------------------------------------------ production
def test_normal_production_cycle_time_and_genealogy(warm):
    c = warm
    c.run(420)
    assert c.state == "EXECUTE"
    assert c.tag("ActiveFaultCode") == 0
    assert c.tag("RejectCount") == 0
    assert c.tag("GoodCount") >= 25
    assert 17000 <= c.tag("AvgCycleTime_ms") <= 21000
    # every shipped serial has a complete, ordered record
    for s in serials_done(c)[:10]:
        g = genealogy(c.mes.db, s)
        ops = [o["op"] for o in g["operations"]]
        assert ops == ["load", "insert", "bearing", "seal", "vision", "screw", "eol", "unload_good"], ops
        kinds = {d["kind"] for d in g["devices"]}
        assert kinds == {"insert", "press_bearing", "press_seal", "vision", "screws", "eol"}
        assert g["first_pass"] == 1


def test_oee_is_product_of_its_factors(warm):
    c = warm
    c.hmi("HMI_Cmd_CountReset")     # the fill-up of the dial (no output yet) is not counted
    c.run(300)
    a, p, q = c.tag("OEE_Availability"), c.tag("OEE_Performance"), c.tag("OEE_Quality")
    assert c.tag("OEE") == pytest.approx(a * p * q)
    assert 0.8 < p <= 1.0 and q == 1.0


def test_cycle_stop_finishes_the_dwell_then_restart(warm):
    c = warm
    c.hmi("HMI_Cmd_Stop")
    assert c.run(30, until=lambda: c.state == "STOPPED")
    serials = list(c.tag("Nest_Serial").data)
    c.run(5)
    assert list(c.tag("Nest_Serial").data) == serials      # nothing moves while stopped
    c.start()
    n = c.tag("TotalCount")
    c.run(60)
    assert c.tag("TotalCount") > n


def test_run_out_empties_the_dial(warm):
    c = warm
    c.hmi("HMI_Cmd_RunOut", True)
    c.run(200)
    assert all(s == "" for s in c.tag("Nest_Serial").data)
    assert c.state == "SUSPENDED"      # starved: nothing to do


# ------------------------------------------------------------------ quality loop
def test_reject_rework_and_reentry(warm):
    """Inverted seal -> vision NOK -> reject lane -> bench rework -> re-entry with
    a reduced route -> shipped OK, counted as reworked, not first pass."""
    c = warm
    c.plant.cfg.rework_success = 1.0
    c.plant.inject("next_seal_inverted")
    c.run(1)
    bad = None
    for _ in range(120):
        c.run(5)
        row = c.mes.db.execute("SELECT serial FROM op_result WHERE op='vision' AND ok=0").fetchone()
        if row:
            bad = row[0]
            break
    assert bad is not None
    assert c.run(400, until=lambda: c.mes.db.execute(
        "SELECT status FROM part WHERE serial=?", (bad,)).fetchone()[0] == "OK")
    g = genealogy(c.mes.db, bad)
    assert g["rework_count"] == 1 and g["first_pass"] == 0
    second = [o["op"] for o in g["operations"] if o["attempt"] == 2]
    assert second == ["load", "vision", "screw", "eol", "unload_good"], second
    assert c.tag("ReworkedGood") >= 1
    assert c.tag("FPY") < 1.0


def test_consecutive_nok_limit_stops_the_cell():
    c = VirtualCell(PlantConfig(seed=4, rates=DefectRates(magnet_defect=1.0).scaled(1.0)))
    c.plant.cfg.rates = DefectRates().scaled(0.0)
    c.plant.cfg.rates.magnet_defect = 1.0
    c.power_up()
    c.start()
    assert c.run(600, until=lambda: c.state == "ABORTED")
    assert c.tag("ActiveFaultCode") == 25
    assert 25 in c.alarms()


def test_tracking_mismatch_part_removed_by_hand(warm):
    c = warm
    pos3 = c.plant.nest_at(3)
    assert c.plant.nests[pos3] is not None
    c.plant.nests[pos3] = None          # someone takes a part off the dial
    assert c.run(40, until=lambda: c.state == "ABORTED")
    assert c.tag("ActiveFaultCode") in (206, 301)


# ------------------------------------------------------------------ equipment faults
@pytest.mark.parametrize("fault,code", [
    ("vacuum_leak", 402), ("dial_pin_stuck", 201), ("camera_offline", 302), ("eol_offline", (503, 504)),
    ("nutrunner_offline", (404, 405))])
def test_equipment_fault_and_recovery(warm, fault, code):
    c = warm
    c.plant.inject(fault)
    assert c.run(90, until=lambda: c.state == "ABORTED"), fault
    codes = code if isinstance(code, tuple) else (code,)
    assert c.tag("ActiveFaultCode") in codes
    assert any(k in c.alarms() for k in codes)
    c.plant.inject(fault, False)
    c.hmi("HMI_Cmd_Reset")
    c.run(1)
    assert c.state == "STOPPED"
    n = c.tag("TotalCount")
    c.start()
    c.run(120)
    assert c.state in ("EXECUTE", "SUSPENDED")
    assert c.tag("TotalCount") > n


def test_eol_tester_dropout_during_a_test_needs_one_reset(warm):
    """The tester drops out in the middle of a 12 s test. Back online it first
    finishes that test; the PLC must wait for it rather than fault 504 again
    (found by the fault-recovery campaign: 2 of 6 dropouts needed a second reset)."""
    c = warm
    assert c.run(60, until=lambda: c.plant.eol["busy"])
    c.plant.inject("eol_offline")
    assert c.run(60, until=lambda: c.state == "ABORTED")
    c.run(3)
    c.plant.inject("eol_offline", False)
    c.run(1)
    c.hmi("HMI_Cmd_Reset")
    c.run(1)
    n = c.tag("TotalCount")
    c.start()
    assert c.run(60, until=lambda: c.tag("TotalCount") > n)
    assert c.state in ("EXECUTE", "SUSPENDED") and 504 not in c.alarms()


def test_robot_drops_part(warm):
    c = warm
    c.plant.inject("robot_drop")
    assert c.run(60, until=lambda: c.state == "ABORTED")
    assert c.tag("ActiveFaultCode") == 105
    c.hmi("HMI_Cmd_Reset")
    c.run(1)
    c.start()
    n = c.tag("TotalCount")
    c.run(120)
    assert c.tag("TotalCount") > n and c.state in ("EXECUTE", "SUSPENDED")


def test_robot_drops_the_last_housing_of_a_tray(warm):
    """The robot loses the last housing of the tray. After the reset it has no
    job, and it must not stay parked above the tray: the drawer cannot go out
    for the tray exchange while the robot is in the tray zone (found by the
    fault-recovery campaign, seed 6: the cell starved for the rest of the run)."""
    c = warm
    assert c.run(120, until=lambda: c.tag("Rob_JobNo") == 1 and c.plant.robot.busy)
    keep = c.tag("Rob_Param") - 1
    c.plant.tray["housing"] = [i == keep for i in range(6)]
    c.plant.inject("robot_drop")
    assert c.run(60, until=lambda: c.state == "ABORTED")
    assert c.tag("ActiveFaultCode") == 105
    c.hmi("HMI_Cmd_Reset")
    c.run(1)
    c.start()
    assert c.run(120, until=lambda: c.plant.drawer >= 0.995)       # tray exchange happens
    n = c.tag("TotalCount")
    c.run(120)
    assert c.tag("TotalCount") > n


def test_mes_offline_no_record_no_release(warm):
    c = warm
    c.mes.online = False
    assert c.run(10, until=lambda: c.state == "ABORTED")
    assert c.tag("ActiveFaultCode") == 22
    total = c.tag("TotalCount")
    c.run(20)
    assert c.tag("TotalCount") == total
    c.mes.online = True
    c.run(1)
    c.hmi("HMI_Cmd_Reset")
    c.run(1)
    c.start()
    c.run(120)
    assert c.tag("TotalCount") > total
    # every unloaded part has a final record
    n_final = c.mes.db.execute("SELECT COUNT(*) FROM op_result WHERE op LIKE 'unload_%'").fetchone()[0]
    assert n_final == c.tag("TotalCount")


def test_tray_exchange_with_operator(warm):
    c = warm
    seen_out = c.run(300, until=lambda: c.plant.drawer >= 0.995)
    assert seen_out
    assert c.run(60, until=lambda: c.plant.drawer <= 0.005)
    assert c.state in ("EXECUTE", "SUSPENDED")


# ------------------------------------------------------------------ modes
def test_mode_change_refused_while_running(warm):
    c = warm
    c.hmi("HMI_ModeReq", 2)
    c.run(0.5)
    assert c.tag("CellMode") == 1
    assert c.tag("HMI_ModeReq") == 1


def test_manual_jog_interlocks():
    c = VirtualCell(PlantConfig(seed=5))
    c.power_up()
    c.hmi("HMI_ModeReq", 2)
    c.run(0.5)
    assert c.tag("CellMode") == 2
    c.hmi("HMI_Jog_CovZ")          # lift down allowed: slide at an end position
    c.run(0.1)
    assert c.tag("Cov_Z")
    c.run(1.0)
    c.hmi("HMI_Jog_CovX")          # slide must not move with the lift down
    c.run(0.5)
    assert not c.tag("Cov_X") and not c.tag("Ilk_CovX")
    c.hmi("HMI_Cmd_Home")
    c.run(1.5)
    assert c.plant.cov_z.ret
    c.hmi("HMI_Jog_Index")
    c.run(3)
    assert c.tag("DialIdx") == 1
    c.hmi("HMI_ModeReq", 1)
    c.run(0.5)
    assert c.tag("CellMode") == 1
