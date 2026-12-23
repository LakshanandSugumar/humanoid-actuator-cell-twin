"""Safety functions SF1-SF6 (docs/03_safety.md), validated on the twin."""

import pytest

from cell.virtual_cell import VirtualCell
from plant.model import PlantConfig
from plant.process import DefectRates


def robot_stops_within(c, seconds):
    t = 0.0
    while t < seconds:
        c.run(0.01)
        t += 0.01
        if c.plant.robot.tcp_speed < 0.002 and c.plant.robot.scale == 0.0:
            return True
    return False


def recover(c):
    c.press("reset")
    c.run(0.5)
    c.hmi("HMI_Cmd_Reset")
    c.run(0.5)
    c.start()


@pytest.mark.parametrize("which", [1, 2])
def test_sf1_estop_stops_everything_and_needs_reset(warm, which):
    c = warm
    setattr(c.plant, f"estop{which}", True)
    assert robot_stops_within(c, 0.5)
    c.run(0.2)
    assert c.state == "ABORTED"
    assert not c.tag("K1K2_On") and not c.plant.k1k2_closed
    assert which in c.alarms()
    # releasing alone does not restart (restart interlock)
    setattr(c.plant, f"estop{which}", False)
    c.run(1)
    assert not c.tag("K1K2_On") and c.tag("Safety_ResetNeeded")
    recover(c)
    n = c.tag("TotalCount")
    c.run(90)
    assert c.state == "EXECUTE" and c.tag("TotalCount") > n


def test_sf1_channel_discrepancy_latches(warm):
    c = warm
    c.plant.inject("es1_ch2_short")
    c.plant.estop1 = True
    c.run(0.5)
    assert 3 in c.alarms()
    c.plant.estop1 = False
    c.press("reset")
    c.run(0.5)
    assert not c.tag("K1K2_On")            # one channel never opened: no reset possible
    c.plant.inject("es1_ch2_short", False)
    c.plant.estop1 = True                  # full actuation with both channels clears it
    c.run(0.3)
    c.plant.estop1 = False
    c.run(0.3)
    c.press("reset")
    c.run(0.5)
    assert c.tag("K1K2_On")


def test_sf2_door(warm):
    c = warm
    c.plant.door2_open = True
    assert robot_stops_within(c, 0.5)
    c.run(0.2)
    assert c.state == "ABORTED" and 5 in c.alarms()
    c.plant.door2_open = False
    recover(c)
    c.run(5)
    assert c.state == "EXECUTE"


def test_sf3_curtain_trips_only_with_hazard(cell):
    c = cell
    # robot in the tray zone: interrupting the curtain trips the cell
    assert c.run(60, until=lambda: c.plant.robot.in_infeed_zone)
    c.plant.hand_in_curtain = 1.0
    c.run(0.3)
    assert c.state == "ABORTED" and 7 in c.alarms()
    c.run(1.0)
    recover(c)
    c.run(3)
    assert c.state == "EXECUTE"
    # robot away from the tray and drawer still: only the drawer is held, no stop
    assert c.run(60, until=lambda: not c.plant.robot.in_infeed_zone and c.plant.robot.tcp[1] < 0.0
                 and not c.tag("Drw_MoveIn") and not c.tag("Drw_MoveOut"))
    c.plant.hand_in_curtain = 0.5
    c.run(0.2)
    assert c.state == "EXECUTE"
    assert 16 in c.alarms() and not c.tag("Drw_StoOff")


def test_sf3_drawer_motion_stops_on_curtain(warm):
    c = warm
    assert c.run(400, until=lambda: c.tag("Drw_MoveOut"))
    c.plant.hand_in_curtain = 0.5
    c.run(0.05)
    pos = c.plant.drawer
    c.run(0.3)
    assert c.plant.drawer == pos           # STO: the drawer does not move
    assert c.state == "ABORTED" and 7 in c.alarms()


def test_sf4_speed_and_separation(warm):
    c = warm
    c.plant.op_manual = "walk_in"
    assert c.run(10, until=lambda: c.plant.scanner["warn"])
    c.run(0.6)
    assert c.tag("Rob_SlsReq") and c.plant.robot.sls_active
    # under SLS the TCP never exceeds 250 mm/s
    vmax = 0.0
    for _ in range(100):
        c.run(0.01)
        vmax = max(vmax, c.plant.robot.tcp_speed)
        if c.plant.scanner["prot"]:
            break
    assert vmax <= 0.26
    assert c.run(10, until=lambda: c.plant.scanner["prot"])
    assert robot_stops_within(c, 0.5)
    assert c.state == "EXECUTE"            # SS2: no abort, no reset
    assert 14 in c.alarms()
    # person leaves: automatic restart after the field is clear for 1 s
    assert c.run(30, until=lambda: c.plant.robot.tcp_speed > 0.01)
    assert not c.tag("Safety_ResetNeeded")


def test_sf5_welded_contactor(warm):
    c = warm
    c.plant.inject("k1k2_welded")
    c.plant.estop1 = True
    c.run(0.5)
    c.plant.estop1 = False
    c.press("reset")
    c.run(1.0)
    assert 10 in c.alarms()
    assert not c.tag("K1K2_On")


def test_sf6_robot_ignores_sls(warm):
    c = warm
    c.plant.inject("robot_sls_ignore")
    c.plant.op_manual = "walk_in"
    assert c.run(10, until=lambda: c.tag("Rob_SlsReq"))
    assert c.run(1.0, until=lambda: 11 in c.alarms())
    c.run(0.3)
    assert not c.tag("Rob_EStopOk") and c.state == "ABORTED"


def test_air_loss_aborts(warm):
    c = warm
    c.plant.inject("air_low")
    c.run(0.3)
    assert c.state == "ABORTED" and c.tag("ActiveFaultCode") == 20


@pytest.mark.parametrize("where", ["just_left", "mid_move", "arriving"])
def test_estop_during_dial_index_keeps_tracking(warm, where):
    """E-stop with the dial between detents: the move must not finish behind the
    PLC's back when power returns, and after restart the PLC completes and counts
    the index, so the nest data still matches the parts (no fault 205/206)."""
    c = warm
    lo, hi = {"just_left": (0.5, 10), "mid_move": (20, 40), "arriving": (45, 59)}[where]
    assert c.run(40, until=lambda: c.plant.outputs.get("Dial_Index")
                 and lo < c.plant.dial_angle % 60 < hi)
    angle = c.plant.dial_angle
    c.plant.estop1 = True
    c.run(1)
    c.plant.estop1 = False
    c.press("reset")
    c.run(2)
    assert c.plant.dial_angle == pytest.approx(angle, abs=2.0)   # no move while ABORTED
    c.hmi("HMI_Cmd_Reset")
    c.run(0.5)
    c.start()
    c.run(60)
    assert c.state == "EXECUTE" and c.alarms() == []
    assert c.tag("DialIdx") == c.plant.dial_index_count()
