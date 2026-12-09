(* Main program, cyclic task (10 ms). Order: time, safety, mode and state,
   stations, manual mode, alarms, production data, lamps. *)

(* OEE and first-pass yield from the state times and the counters.
   Planned time: every state but STOPPED (a stop pressed by the operator is a
   planned stop). Run time: EXECUTE and STOPPING. Starved and blocked time
   (SUSPENDED) and ABORTED time are availability losses. *)
FUNCTION_BLOCK FB_Production
VAR_INPUT
    State : INT;
    Dt_s  : REAL;
    CountReset : BOOL;
END_VAR
    IF CountReset THEN
        TotalCount := 0; GoodCount := 0; RejectCount := 0;
        FirstPassTotal := 0; FirstPassGood := 0; ReworkedGood := 0;
        PlannedTime_s := 0.0; RunTime_s := 0.0; DownTime_s := 0.0;
        StarvedTime_s := 0.0; BlockedTime_s := 0.0;
    END_IF
    IF State <> ST_STOPPED THEN
        PlannedTime_s := PlannedTime_s + Dt_s;
    END_IF
    IF State = ST_EXECUTE OR State = ST_STOPPING THEN
        RunTime_s := RunTime_s + Dt_s;
    ELSIF State = ST_ABORTED THEN
        DownTime_s := DownTime_s + Dt_s;
    ELSIF State = ST_SUSPENDED THEN
        IF Blocked THEN
            BlockedTime_s := BlockedTime_s + Dt_s;
        ELSE
            StarvedTime_s := StarvedTime_s + Dt_s;
        END_IF
    END_IF
    IF PlannedTime_s > 0.0 THEN
        OEE_Availability := RunTime_s / PlannedTime_s;
    ELSE
        OEE_Availability := 0.0;
    END_IF
    IF RunTime_s > 0.0 THEN
        OEE_Performance := MIN(1.0, DINT_TO_REAL(IdealCycleTime_ms) / 1000.0 * DINT_TO_REAL(TotalCount) / RunTime_s);
    ELSE
        OEE_Performance := 0.0;
    END_IF
    IF TotalCount > 0 THEN
        OEE_Quality := DINT_TO_REAL(GoodCount) / DINT_TO_REAL(TotalCount);
    ELSE
        OEE_Quality := 0.0;
    END_IF
    OEE := OEE_Availability * OEE_Performance * OEE_Quality;
    IF FirstPassTotal > 0 THEN
        FPY := DINT_TO_REAL(FirstPassGood) / DINT_TO_REAL(FirstPassTotal);
    ELSE
        FPY := 0.0;
    END_IF
END_FUNCTION_BLOCK


PROGRAM PRG_Main
VAR
    safety   : FB_CellSafety;
    infeed   : FB_Infeed;
    robot    : FB_Robot;
    vision   : FB_Vision;
    screw    : FB_Screw;
    eol      : FB_Eol;
    unload   : FB_Unload;
    dial     : FB_Dial;
    alarms   : FB_Alarms;
    prod     : FB_Production;
    tHorn    : TON;
    tFlash   : TON;
    tMes     : TON;
    tStarve  : TON;
    rstHold  : TOF;
    rStartPb : R_TRIG;
    rResetPb : R_TRIG;
    rJogIdx, rCovX, rCovZ, rCovVac, rEolC, rEolP, rUnlX, rUnlZ, rUnlG, rDiv : R_TRIG;
    flash    : BOOL;
    startCmd, stopCmd, resetCmd : BOOL;
    run, init, auto : BOOL;
    stationFault : INT;
    toolsHome, motorPending : BOOL;
    lastMode : INT := 1;
    lastHeartbeat : DINT;
    refused, modeRefused : BOOL;
    i, k, dummy_i : INT;
    dummy : BOOL;
END_VAR
    PlcTime_ms := PlcTime_ms + ScanMs;
    tFlash(IN := NOT tFlash.Q, PT := T#500ms);
    IF tFlash.Q THEN flash := NOT flash; END_IF

    (* ---------------- commands ---------------- *)
    rStartPb(CLK := PB_Start);
    rResetPb(CLK := PB_Reset);
    startCmd := HMI_Cmd_Start OR rStartPb.Q;
    stopCmd := HMI_Cmd_Stop OR NOT PB_Stop;
    resetCmd := HMI_Cmd_Reset OR rResetPb.Q;
    rstHold(IN := resetCmd, PT := T#300ms);
    RunOut := HMI_Cmd_RunOut;

    (* MES heartbeat: the MES counts up, a stale value for 2 s means offline *)
    tMes(IN := Mes_Heartbeat = lastHeartbeat, PT := T#2s);
    lastHeartbeat := Mes_Heartbeat;
    Mes_Online := NOT tMes.Q;

    (* ---------------- safety ---------------- *)
    safety(ES1_Ch1 := ES1_Ch1, ES1_Ch2 := ES1_Ch2, ES2_Ch1 := ES2_Ch1, ES2_Ch2 := ES2_Ch2,
           DR1_Ch1 := DR1_Ch1, DR1_Ch2 := DR1_Ch2, DR2_Ch1 := DR2_Ch1, DR2_Ch2 := DR2_Ch2,
           LC_1 := LC_OSSD1, LC_2 := LC_OSSD2, Prot_1 := SC_Prot1, Prot_2 := SC_Prot2,
           Warn_1 := SC_Warn1, Warn_2 := SC_Warn2, K1K2_Off := K1K2_Off, ResetBtn := PB_Reset,
           RobInInfeedZone := Rob_InInfeedZone, DrawerMoving := Drw_MoveIn OR Drw_MoveOut,
           RobSlsActive := Rob_SlsActive, RobStandstill := Rob_StandstillOk,
           ManualMode := CellMode = MODE_MANUAL);
    K1K2_On := safety.K1K2_Enable;
    Rob_EStopOk := safety.RobEStopOk;
    Rob_ProtStopOk := safety.RobProtStopOk;
    Rob_SlsReq := safety.RobSlsReq;
    Drw_StoOff := safety.DrawerStoOff;
    Safety_EStopOk := safety.EStopOk;
    Safety_DoorsOk := safety.DoorsOk;
    Safety_LcClear := safety.LcClear;
    Safety_LcTrip := safety.LcTrip;
    Safety_ProtClear := safety.ProtClear;
    Safety_WarnClear := safety.WarnClear;
    Safety_PowerOn := safety.PowerOn;
    Safety_ResetNeeded := safety.ResetNeeded;
    Safety_SlsReq := safety.RobSlsReq;
    Safety_RobotPaused := safety.RobotPaused;

    (* ---------------- mode and state ---------------- *)
    stationFault := 0;
    IF dial.Fault <> 0 THEN stationFault := dial.Fault; END_IF
    IF unload.Fault <> 0 THEN stationFault := unload.Fault; END_IF
    IF eol.Fault <> 0 THEN stationFault := eol.Fault; END_IF
    IF screw.Fault <> 0 THEN stationFault := screw.Fault; END_IF
    IF vision.Fault <> 0 THEN stationFault := vision.Fault; END_IF
    IF robot.Fault <> 0 THEN stationFault := robot.Fault; END_IF
    IF infeed.Fault <> 0 THEN stationFault := infeed.Fault; END_IF
    FOR k := 1 TO 7 DO
        IF NokStreak[k] >= NOK_LIMIT AND stationFault = 0 THEN stationFault := 25; END_IF
    END_FOR

    toolsHome := Cov_ZUp AND Cov_XRet AND Unl_ZUp AND Eol_PlugOut AND Eol_Unclamped
                 AND NOT Dial_PinRetract;
    AllHome := toolsHome AND Rob_ClearOfDial AND Dial_InPos AND Unl_XIn AND NOT Unl_HasPart;

    init := FALSE;
    modeRefused := FALSE;
    IF HMI_ModeReq <> CellMode THEN
        IF CellState = ST_STOPPED OR CellState = ST_ABORTED THEN
            CellMode := HMI_ModeReq;
            IF CellMode = MODE_AUTO THEN init := TRUE; END_IF
        ELSE
            modeRefused := TRUE;
            HMI_ModeReq := CellMode;
        END_IF
    END_IF
    auto := CellMode = MODE_AUTO;

    refused := FALSE;
    CASE CellState OF
    0:  (* STOPPED *)
        IF startCmd THEN
            IF auto AND Safety_PowerOn AND Air_Ok AND stationFault = 0 AND Mes_Online
               AND (AllHome OR lastMode = MODE_AUTO) THEN
                CellState := ST_STARTING;
            ELSE
                refused := TRUE;
            END_IF
        END_IF
    1:  (* STARTING: horn, then go *)
        IF tHorn.Q THEN CellState := ST_EXECUTE; END_IF
        IF stopCmd THEN CellState := ST_STOPPED; END_IF
    2, 3:  (* EXECUTE / SUSPENDED *)
        IF stopCmd THEN
            CellState := ST_STOPPING;
        ELSIF Starved OR Blocked THEN
            CellState := ST_SUSPENDED;
        ELSE
            CellState := ST_EXECUTE;
        END_IF
    4:  (* STOPPING: finish the dwell *)
        IF dial.AllDone AND dial.Step = 0 THEN CellState := ST_STOPPED; END_IF
    5:  (* ABORTED: reset needs power back and no station fault *)
        IF resetCmd AND Safety_PowerOn AND Air_Ok THEN
            FOR k := 1 TO 7 DO NokStreak[k] := 0; END_FOR
        END_IF
        (* the stations clear their faults on the reset pulse later in this scan:
           hold the reset for 300 ms so one press is enough *)
        IF rstHold.Q AND Safety_PowerOn AND Air_Ok AND stationFault = 0 AND Mes_Online THEN
            CellState := ST_STOPPED;
            ActiveFaultCode := 0;
        END_IF
    END_CASE
    IF CellState <> ST_STOPPED AND CellState <> ST_ABORTED THEN
        IF NOT Safety_PowerOn OR NOT Air_Ok OR stationFault <> 0 OR NOT Mes_Online THEN
            IF ActiveFaultCode = 0 THEN
                IF NOT Safety_PowerOn THEN
                    ActiveFaultCode := 13;
                    IF NOT Safety_EStopOk THEN ActiveFaultCode := 1; END_IF
                    IF NOT Safety_DoorsOk THEN ActiveFaultCode := 4; END_IF
                    IF Safety_LcTrip THEN ActiveFaultCode := 7; END_IF
                ELSIF NOT Air_Ok THEN
                    ActiveFaultCode := 20;
                ELSIF NOT Mes_Online THEN
                    ActiveFaultCode := 22;
                ELSE
                    ActiveFaultCode := stationFault;
                END_IF
            END_IF
            CellState := ST_ABORTED;
        END_IF
    ELSIF CellState = ST_STOPPED AND (stationFault <> 0 OR (NOT Safety_PowerOn AND auto)) THEN
        CellState := ST_ABORTED;
        IF ActiveFaultCode = 0 THEN ActiveFaultCode := stationFault; END_IF
    END_IF
    tHorn(IN := CellState = ST_STARTING, PT := T#2s);
    lastMode := CellMode;

    CASE CellState OF
    0: StateText := 'STOPPED';
    1: StateText := 'STARTING';
    2: StateText := 'EXECUTE';
    3: StateText := 'SUSPENDED';
    4: StateText := 'STOPPING';
    5: StateText := 'ABORTED';
    END_CASE

    (* ---------------- stations ---------------- *)
    run := auto AND (CellState = ST_EXECUTE OR CellState = ST_SUSPENDED OR CellState = ST_STOPPING);
    motorPending := FALSE;
    FOR k := 1 TO 6 DO
        IF Todo(k, OP_INSERT) THEN motorPending := TRUE; END_IF
    END_FOR
    IF init THEN
        FOR k := 1 TO 6 DO Pos_Done[k] := FALSE; END_FOR
    END_IF
    IF auto THEN
        infeed(Run := run, Reset := resetCmd, Init := init, MotorPending := motorPending);
        robot(Run := run, Reset := resetCmd, Init := init);
        vision(Run := run, Reset := resetCmd, Init := init);
        screw(Run := run, Reset := resetCmd, Init := init);
        eol(Run := run, Reset := resetCmd, Init := init);
        unload(Run := run, Reset := resetCmd, Init := init);
        dial(Run := run, Reset := resetCmd, Init := init, Permit := toolsHome AND Rob_ClearOfDial,
             NoIndex := CellState = ST_STOPPING, ManualIndex := FALSE);
        Blocked := unload.Blocked <> 0;
        (* starved: waiting for material (tray, presenter, cover magazine), debounced 2 s *)
        tStarve(IN := dial.EmptyDwell OR (robot.Waiting >= 1 AND robot.Waiting <= 3)
                      OR (screw.MagEmptyWait AND screw.Step = 10), PT := T#2s);
        Starved := tStarve.Q;
    ELSE
        (* ---------------- manual mode (cell stopped) ---------------- *)
        Rob_Start := FALSE;
        Ilk_CovX := Cov_ZUp;
        Ilk_CovZ := (Cov_XRet OR Cov_XExt) AND Dial_InPos;
        Ilk_EolClamp := Dial_InPos AND Dial_PinIn AND Eol_PlugOut;
        Ilk_EolPlug := Eol_Clamped OR Eol_Plug;
        Ilk_UnlX := Unl_ZUp;
        Ilk_UnlZ := Unl_XIn OR Unl_XOut;
        Ilk_Drawer := NOT Rob_InInfeedZone AND Safety_LcClear;
        Ilk_Index := toolsHome AND Rob_ClearOfDial AND Safety_PowerOn;
        rJogIdx(CLK := HMI_Jog_Index);
        rCovX(CLK := HMI_Jog_CovX);
        rCovZ(CLK := HMI_Jog_CovZ);
        rCovVac(CLK := HMI_Jog_CovVac);
        rEolC(CLK := HMI_Jog_EolClamp);
        rEolP(CLK := HMI_Jog_EolPlug);
        rUnlX(CLK := HMI_Jog_UnlX);
        rUnlZ(CLK := HMI_Jog_UnlZ);
        rUnlG(CLK := HMI_Jog_UnlGrip);
        rDiv(CLK := HMI_Jog_Div);
        IF rCovX.Q AND Ilk_CovX THEN Cov_X := NOT Cov_X; END_IF
        IF rCovZ.Q AND Ilk_CovZ THEN Cov_Z := NOT Cov_Z; END_IF
        IF rCovVac.Q THEN Cov_Vac := NOT Cov_Vac; END_IF
        IF rEolC.Q AND Ilk_EolClamp THEN Eol_Clamp := NOT Eol_Clamp; END_IF
        IF rEolP.Q AND Ilk_EolPlug THEN Eol_Plug := NOT Eol_Plug; END_IF
        IF rUnlX.Q AND Ilk_UnlX THEN Unl_X := NOT Unl_X; END_IF
        IF rUnlZ.Q AND Ilk_UnlZ THEN Unl_Z := NOT Unl_Z; END_IF
        IF rUnlG.Q THEN Unl_Grip := NOT Unl_Grip; END_IF
        IF rDiv.Q THEN Div_Reject := NOT Div_Reject; END_IF
        Drw_MoveIn := HMI_Jog_DrawerIn AND Ilk_Drawer AND NOT Drw_IsIn;
        Drw_MoveOut := HMI_Jog_DrawerOut AND Ilk_Drawer AND NOT Drw_IsOut AND NOT HMI_Jog_DrawerIn;
        IF HMI_Cmd_Home THEN
            Cov_Z := FALSE; Unl_Z := FALSE; Eol_Plug := FALSE; Cov_Vac := FALSE;
        END_IF
        IF HMI_Cmd_Home AND Cov_ZUp THEN Cov_X := FALSE; END_IF
        IF HMI_Cmd_Home AND Unl_ZUp THEN Unl_X := FALSE; END_IF
        IF HMI_Cmd_Home AND Eol_PlugOut THEN Eol_Clamp := FALSE; END_IF
        dial(Run := FALSE, Reset := resetCmd, Init := FALSE, Permit := Ilk_Index,
             NoIndex := TRUE, ManualIndex := rJogIdx.Q AND Ilk_Index);
    END_IF
    Out_Conv := Safety_PowerOn AND (run OR CellMode = MODE_MANUAL);

    (* ---------------- alarms ---------------- *)
    FOR i := 1 TO ALARM_COUNT DO Alarm_Request[i] := FALSE; END_FOR
    dummy := SetAlarm(1, safety.Alm_ES1);
    dummy := SetAlarm(2, safety.Alm_ES2);
    dummy := SetAlarm(3, safety.Alm_ESDisc);
    dummy := SetAlarm(4, safety.Alm_DR1);
    dummy := SetAlarm(5, safety.Alm_DR2);
    dummy := SetAlarm(6, safety.Alm_DRDisc);
    dummy := SetAlarm(7, safety.Alm_LcTrip);
    dummy := SetAlarm(8, safety.Alm_LcDisc);
    dummy := SetAlarm(9, safety.Alm_ScDisc);
    dummy := SetAlarm(10, safety.Alm_Edm);
    dummy := SetAlarm(11, safety.Alm_SlsFb);
    dummy := SetAlarm(12, safety.Alm_SS2);
    dummy := SetAlarm(13, Safety_ResetNeeded);
    dummy := SetAlarm(14, Safety_RobotPaused AND auto);
    dummy := SetAlarm(15, NOT Safety_WarnClear AND Safety_ProtClear);
    dummy := SetAlarm(16, NOT Safety_LcClear AND NOT Safety_LcTrip);
    dummy := SetAlarm(17, Starved AND CellState = ST_SUSPENDED);
    dummy := SetAlarm(20, NOT Air_Ok);
    dummy := SetAlarm(21, refused);
    dummy := SetAlarm(22, NOT Mes_Online);
    dummy := SetAlarm(23, robot.mes.Waiting OR vision.mes.Waiting OR screw.mes.Waiting
                          OR eol.mes.Waiting OR unload.mes.Waiting);
    dummy := SetAlarm(24, modeRefused);
    dummy := SetAlarm(25, stationFault = 25);
    dummy := SetAlarm(102, TrayExchangeReq AND Drw_IsOut);
    dummy := SetAlarm(infeed.Fault, infeed.Fault <> 0);
    dummy := SetAlarm(robot.Fault, robot.Fault <> 0);
    dummy := SetAlarm(vision.Fault, vision.Fault <> 0);
    dummy := SetAlarm(screw.Fault, screw.Fault <> 0);
    dummy := SetAlarm(401, screw.MagEmptyWait AND screw.Step = 10);
    dummy := SetAlarm(eol.Fault, eol.Fault <> 0);
    dummy := SetAlarm(unload.Fault, unload.Fault <> 0);
    dummy := SetAlarm(unload.Blocked, unload.Blocked <> 0);
    dummy := SetAlarm(dial.Fault, dial.Fault <> 0);
    alarms(Ack := HMI_Cmd_Ack OR resetCmd);

    (* ---------------- production data ---------------- *)
    prod(State := CellState, Dt_s := DINT_TO_REAL(ScanMs) / 1000.0, CountReset := HMI_Cmd_CountReset);

    (* ---------------- lamps ---------------- *)
    Stack_Green := CellState = ST_EXECUTE;
    Stack_Amber := CellState = ST_SUSPENDED OR CellState = ST_STOPPING OR (CellState = ST_STARTING AND flash)
                   OR NOT Safety_WarnClear;
    Stack_Red := CellState = ST_ABORTED;
    Stack_Blue := (TrayExchangeReq AND Drw_IsOut) OR Rej_LaneFull;
    Horn := CellState = ST_STARTING;
    Lamp_Reset := Safety_ResetNeeded AND flash;

    (* HMI command pulses are consumed here *)
    HMI_Cmd_Start := FALSE;
    HMI_Cmd_Stop := FALSE;
    HMI_Cmd_Reset := FALSE;
    HMI_Cmd_Ack := FALSE;
    HMI_Cmd_CountReset := FALSE;
    HMI_Cmd_Home := FALSE;
    HMI_Jog_Index := FALSE;
    HMI_Jog_CovX := FALSE; HMI_Jog_CovZ := FALSE; HMI_Jog_CovVac := FALSE;
    HMI_Jog_EolClamp := FALSE; HMI_Jog_EolPlug := FALSE;
    HMI_Jog_UnlX := FALSE; HMI_Jog_UnlZ := FALSE; HMI_Jog_UnlGrip := FALSE; HMI_Jog_Div := FALSE;
END_PROGRAM
