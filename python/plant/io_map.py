"""I/O list of the actuator assembly and test cell: the single source.

``tools/gen_io.py`` turns this table into ``plc/st/GVL_IO.st`` (global
variables with %I / %Q addresses) and ``docs/io_list.csv``. The plant model
writes every input and reads every output by these names, so the PLC program,
the simulation and the documentation can never disagree about a signal.

Columns: name, direction (I/Q), IEC type, group, description.
Safety inputs are dual channel (Ch1/Ch2 or OSSD1/OSSD2) and TRUE when healthy
(NC contacts, OSSD on). On a real cell they go to a safety PLC or relay.
"""

from __future__ import annotations

IO = [
    # ------------------------------------------------------------ safety
    ("ES1_Ch1", "I", "BOOL", "safety", "E-stop operator panel, channel 1 (TRUE = released)"),
    ("ES1_Ch2", "I", "BOOL", "safety", "E-stop operator panel, channel 2"),
    ("ES2_Ch1", "I", "BOOL", "safety", "E-stop rework bench, channel 1"),
    ("ES2_Ch2", "I", "BOOL", "safety", "E-stop rework bench, channel 2"),
    ("DR1_Ch1", "I", "BOOL", "safety", "Rear guard door 1 interlock, channel 1 (TRUE = closed)"),
    ("DR1_Ch2", "I", "BOOL", "safety", "Rear guard door 1 interlock, channel 2"),
    ("DR2_Ch1", "I", "BOOL", "safety", "Rear guard door 2 interlock, channel 1"),
    ("DR2_Ch2", "I", "BOOL", "safety", "Rear guard door 2 interlock, channel 2"),
    ("LC_OSSD1", "I", "BOOL", "safety", "Tray-load light curtain OSSD 1 (TRUE = clear)"),
    ("LC_OSSD2", "I", "BOOL", "safety", "Tray-load light curtain OSSD 2"),
    ("SC_Prot1", "I", "BOOL", "safety", "Laser scanner protective field OSSD 1 (TRUE = clear)"),
    ("SC_Prot2", "I", "BOOL", "safety", "Laser scanner protective field OSSD 2"),
    ("SC_Warn1", "I", "BOOL", "safety", "Laser scanner warning field output 1 (TRUE = clear)"),
    ("SC_Warn2", "I", "BOOL", "safety", "Laser scanner warning field output 2"),
    ("K1K2_Off", "I", "BOOL", "safety", "Safety contactors K1/K2 mirror contacts in series (TRUE = both open)"),
    ("Rob_StandstillOk", "I", "BOOL", "safety", "Robot safety controller: safe standstill monitored"),
    ("Rob_SlsActive", "I", "BOOL", "safety", "Robot safety controller: safely limited speed active"),
    ("Rob_InInfeedZone", "I", "BOOL", "safety", "Robot safe zone output: tool inside the tray/drawer zone"),
    ("SC_PersonX_mm", "I", "INT", "safety", "Scanner person tracking: nearest person X (mm, diagnostic only)"),
    ("SC_PersonY_mm", "I", "INT", "safety", "Scanner person tracking: nearest person Y (mm, diagnostic only)"),
    ("K1K2_On", "Q", "BOOL", "safety", "Safety contactors K1/K2: power to dial, nutrunner, EOL drive, air dump valve"),
    ("Rob_EStopOk", "Q", "BOOL", "safety", "To robot external E-stop input (FALSE = stop cat. 1)"),
    ("Rob_ProtStopOk", "Q", "BOOL", "safety", "To robot protective stop input (FALSE = SS2 stop, auto restart)"),
    ("Rob_SlsReq", "Q", "BOOL", "safety", "To robot: safely limited speed request (250 mm/s)"),
    ("Drw_StoOff", "Q", "BOOL", "safety", "Drawer drive safe torque off released (FALSE = STO active)"),
    # ------------------------------------------------------------ operator panel
    ("PB_Start", "I", "BOOL", "panel", "Start push button"),
    ("PB_Stop", "I", "BOOL", "panel", "Stop push button (NC, TRUE = not pressed)"),
    ("PB_Reset", "I", "BOOL", "panel", "Safety reset push button (in sight of the cell)"),
    ("PB_TrayLoaded", "I", "BOOL", "panel", "Tray loaded push button at the drawer"),
    ("Air_Ok", "I", "BOOL", "panel", "Main air pressure switch"),
    ("Lamp_Reset", "Q", "BOOL", "panel", "Reset button lamp (flashing = reset needed)"),
    ("Stack_Red", "Q", "BOOL", "panel", "Stack light red"),
    ("Stack_Amber", "Q", "BOOL", "panel", "Stack light amber"),
    ("Stack_Green", "Q", "BOOL", "panel", "Stack light green"),
    ("Stack_Blue", "Q", "BOOL", "panel", "Stack light blue (operator call: tray / rework lane)"),
    ("Horn", "Q", "BOOL", "panel", "Start-up warning horn"),
    # ------------------------------------------------------------ infeed (kitted trays)
    ("Drw_IsIn", "I", "BOOL", "infeed", "Drawer in (tray at robot)"),
    ("Drw_IsOut", "I", "BOOL", "infeed", "Drawer out (tray at operator)"),
    ("Drw_TrayPresent", "I", "BOOL", "infeed", "Kitted tray present on the drawer"),
    ("Tray_HousingPresent", "I", "WORD", "infeed", "Housing part-present sensors, bit n = nest n+1 (6 nests)"),
    ("Tray_HousingOrientOk", "I", "WORD", "infeed", "Housing orientation (key flat) sensors, bit n = nest n+1"),
    ("Tray_MotorPresent", "I", "WORD", "infeed", "Motor-gear sub-assembly part-present sensors, bit n = nest n+1"),
    ("Rwk_NestPresent", "I", "BOOL", "infeed", "Rework re-entry nest occupied"),
    ("Fdr_BearingReady", "I", "BOOL", "infeed", "Bearing presenter: part at pick position"),
    ("Fdr_SealReady", "I", "BOOL", "infeed", "Seal presenter: part at pick position"),
    ("Drw_MoveIn", "Q", "BOOL", "infeed", "Drawer drive: move in"),
    ("Drw_MoveOut", "Q", "BOOL", "infeed", "Drawer drive: move out"),
    # ------------------------------------------------------------ rotary dial table
    ("Dial_InPos", "I", "BOOL", "dial", "Dial in position (cam switch)"),
    ("Dial_PinIn", "I", "BOOL", "dial", "Lock pin engaged"),
    ("Dial_PinOut", "I", "BOOL", "dial", "Lock pin retracted"),
    ("Dial_DriveFault", "I", "BOOL", "dial", "Dial servo drive fault"),
    ("Dial_NestOcc", "I", "WORD", "dial", "Nest occupied sensors by station position, bit n = position n+1"),
    ("Dial_Index", "Q", "BOOL", "dial", "Dial drive: index one station (60 deg) while TRUE"),
    ("Dial_PinRetract", "Q", "BOOL", "dial", "Lock pin cylinder: retract"),
    # ------------------------------------------------------------ 6-axis robot (fieldbus handshake)
    ("Rob_Ready", "I", "BOOL", "robot", "Robot in remote auto, program running, no fault"),
    ("Rob_Busy", "I", "BOOL", "robot", "Robot executing a job"),
    ("Rob_Done", "I", "BOOL", "robot", "Job finished (held until Rob_Start drops)"),
    ("Rob_JobEcho", "I", "INT", "robot", "Job number being executed / finished"),
    ("Rob_Result", "I", "INT", "robot", "Job result: 0 OK, else process NOK code"),
    ("Rob_InHome", "I", "BOOL", "robot", "Robot in home position"),
    ("Rob_ClearOfDial", "I", "BOOL", "robot", "Robot outside the dial envelope"),
    ("Rob_Fault", "I", "BOOL", "robot", "Robot controller fault"),
    ("Rob_SpeedPct", "I", "INT", "robot", "Actual speed override in percent"),
    ("Rob_JobNo", "Q", "INT", "robot", "Job to run (1 load housing, 2 load rework part, 3 insert motor, 4 press bearing, 5 press seal, 9 home)"),
    ("Rob_Param", "Q", "INT", "robot", "Job parameter: tray nest number"),
    ("Rob_Start", "Q", "BOOL", "robot", "Job start (hold until Rob_Done)"),
    ("Rob_FaultReset", "Q", "BOOL", "robot", "Robot fault reset"),
    # ------------------------------------------------------------ P1: DMC reader
    ("Dmc_Done", "I", "BOOL", "p1", "DMC reader: read finished"),
    ("Dmc_Ok", "I", "BOOL", "p1", "DMC reader: code decoded"),
    ("Dmc_Trigger", "Q", "BOOL", "p1", "DMC reader: trigger"),
    # ------------------------------------------------------------ P3: vision
    ("Vis_Ready", "I", "BOOL", "p3", "Vision system ready"),
    ("Vis_Done", "I", "BOOL", "p3", "Inspection finished"),
    ("Vis_Pass", "I", "BOOL", "p3", "Inspection pass"),
    ("Vis_Code", "I", "INT", "p3", "Inspection fail code (0 = pass)"),
    ("Vis_Trigger", "Q", "BOOL", "p3", "Inspection trigger"),
    # ------------------------------------------------------------ P4: cover placer + screwdriving
    ("Cov_XExt", "I", "BOOL", "p4", "Cover slide over the dial"),
    ("Cov_XRet", "I", "BOOL", "p4", "Cover slide over the magazine"),
    ("Cov_ZDown", "I", "BOOL", "p4", "Cover lift down"),
    ("Cov_ZUp", "I", "BOOL", "p4", "Cover lift up"),
    ("Cov_VacOk", "I", "BOOL", "p4", "Cover vacuum switch"),
    ("Cov_MagEmpty", "I", "BOOL", "p4", "Cover magazine empty"),
    ("Nr_Ready", "I", "BOOL", "p4", "Screwdriving system ready (spindle, feeder, gantry)"),
    ("Nr_Busy", "I", "BOOL", "p4", "Screwdriving cycle running"),
    ("Nr_Done", "I", "BOOL", "p4", "Screwdriving cycle finished"),
    ("Nr_Ok", "I", "BOOL", "p4", "All screws in torque and angle window"),
    ("Nr_ScrewOkMask", "I", "WORD", "p4", "Per-screw result, bit n = screw n+1 OK"),
    ("Cov_X", "Q", "BOOL", "p4", "Cover slide: extend over the dial"),
    ("Cov_Z", "Q", "BOOL", "p4", "Cover lift: down"),
    ("Cov_Vac", "Q", "BOOL", "p4", "Cover vacuum on"),
    ("Nr_Start", "Q", "BOOL", "p4", "Screwdriving cycle start"),
    ("Nr_Prog", "Q", "INT", "p4", "Screwdriving program (1 = 6x M4 cover, star pattern)"),
    # ------------------------------------------------------------ P5: end-of-line test
    ("Eol_Clamped", "I", "BOOL", "p5", "Test fixture clamped"),
    ("Eol_Unclamped", "I", "BOOL", "p5", "Test fixture open"),
    ("Eol_PlugIn", "I", "BOOL", "p5", "Power/encoder connector engaged"),
    ("Eol_PlugOut", "I", "BOOL", "p5", "Connector retracted"),
    ("Eol_Ready", "I", "BOOL", "p5", "EOL tester ready"),
    ("Eol_Busy", "I", "BOOL", "p5", "EOL test running"),
    ("Eol_Done", "I", "BOOL", "p5", "EOL test finished"),
    ("Eol_Pass", "I", "BOOL", "p5", "EOL grade pass"),
    ("Eol_FailCode", "I", "INT", "p5", "EOL fail code (0 = pass)"),
    ("Eol_Clamp", "Q", "BOOL", "p5", "Fixture clamp"),
    ("Eol_Plug", "Q", "BOOL", "p5", "Connector engage"),
    ("Eol_Start", "Q", "BOOL", "p5", "EOL test start"),
    # ------------------------------------------------------------ P6: unload and sort
    ("Unl_ZDown", "I", "BOOL", "p6", "Unload gripper down"),
    ("Unl_ZUp", "I", "BOOL", "p6", "Unload gripper up"),
    ("Unl_XOut", "I", "BOOL", "p6", "Unload slide over the chutes"),
    ("Unl_XIn", "I", "BOOL", "p6", "Unload slide over the dial"),
    ("Unl_HasPart", "I", "BOOL", "p6", "Part in unload gripper"),
    ("Div_RejectPos", "I", "BOOL", "p6", "Diverter in reject position"),
    ("Div_GoodPos", "I", "BOOL", "p6", "Diverter in good position"),
    ("Out_GoodFull", "I", "BOOL", "p6", "Good-part outfeed conveyor full"),
    ("Rej_LaneFull", "I", "BOOL", "p6", "Reject/rework lane full"),
    ("Rej_Entry", "I", "BOOL", "p6", "Reject lane entry photo eye"),
    ("Out_Entry", "I", "BOOL", "p6", "Good outfeed entry photo eye"),
    ("Unl_Z", "Q", "BOOL", "p6", "Unload gripper: down"),
    ("Unl_X", "Q", "BOOL", "p6", "Unload slide: out over the chutes"),
    ("Unl_Grip", "Q", "BOOL", "p6", "Unload gripper: close"),
    ("Div_Reject", "Q", "BOOL", "p6", "Diverter to reject lane"),
    ("Out_Conv", "Q", "BOOL", "p6", "Good outfeed conveyor run"),
]

INPUTS = [r[0] for r in IO if r[1] == "I"]
OUTPUTS = [r[0] for r in IO if r[1] == "Q"]
TYPES = {r[0]: r[2] for r in IO}


def addresses() -> dict[str, str]:
    """IEC addresses: BOOL on %IX/%QX bytes 0.., INT/WORD on %IW/%QW from 100."""
    out: dict[str, str] = {}
    for d in ("I", "Q"):
        bit = 0
        word = 100
        for name, direction, typ, _g, _desc in IO:
            if direction != d:
                continue
            if typ == "BOOL":
                out[name] = f"%{d}X{bit // 8}.{bit % 8}"
                bit += 1
            else:
                out[name] = f"%{d}W{word}"
                word += 2
    return out
