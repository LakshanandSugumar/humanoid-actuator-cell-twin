(* Station step chains. Every station works on the nest that the dial has
   brought to its position, during one dwell (dial locked), then sets
   Pos_Done[pos]. The dial indexes when every position is done.

   Conventions in every block:
     Run    TRUE in EXECUTE / SUSPENDED / STOPPING (Auto). FALSE freezes the
            chain in its step (outputs held; K1/K2 and the air dump remove
            the energy on a safety stop).
     Reset  fault reset pulse: clears Fault, the step re-runs.
     Init   puts the chain back to step 0 (entering Auto from Manual).
     Fault  latched equipment fault code (0 = none): the cell aborts.
   A process NOK (press force out of window, vision fail, torque NOK, EOL
   fail) is not a fault: it is booked on the part with RecordOp and the part
   goes to the reject lane. *)


(* ------------------------------------------------------------------ *)
(* Infeed: drawer with kitted trays (6 housings + 6 motor-gear units)  *)
(* ------------------------------------------------------------------ *)
FUNCTION NextHousing : INT
VAR
    i : INT;
END_VAR
    NextHousing := 0;
    FOR i := 6 TO 1 BY -1 DO
        IF BitSet(Tray_HousingPresent, i) AND BitSet(Tray_HousingOrientOk, i)
           AND NOT BitSet(Tray_HousingUsed, i) THEN
            NextHousing := i;
        END_IF
    END_FOR
END_FUNCTION


FUNCTION NextMotor : INT
VAR
    i : INT;
END_VAR
    NextMotor := 0;
    FOR i := 6 TO 1 BY -1 DO
        IF BitSet(Tray_MotorPresent, i) AND NOT BitSet(Tray_MotorUsed, i) THEN
            NextMotor := i;
        END_IF
    END_FOR
END_FUNCTION


FUNCTION_BLOCK FB_Infeed
VAR_INPUT
    Run, Reset, Init : BOOL;
    MotorPending : BOOL;     (* a part on the dial still needs a motor *)
END_VAR
VAR_OUTPUT
    Fault : INT;
    Step  : INT;
END_VAR
VAR
    tmr    : FB_StepTimer;
    rLoaded: R_TRIG;
    i      : INT;
    want   : BOOL;
    trayMs : DINT;
END_VAR
    IF Init THEN Step := 0; Drw_MoveIn := FALSE; Drw_MoveOut := FALSE; END_IF
    IF Reset THEN Fault := 0; END_IF
    rLoaded(CLK := PB_TrayLoaded);
    (* the drive timer does not run while the curtain holds the drawer *)
    tmr(Step := Step, Run := Run AND Fault = 0 AND Safety_LcClear);

    (* housings with the key flat in the wrong place are skipped, not picked *)
    IF Drw_IsIn THEN
        FOR i := 1 TO 6 DO
            IF BitSet(Tray_HousingPresent, i) AND NOT BitSet(Tray_HousingOrientOk, i)
               AND NOT BitSet(Tray_HousingUsed, i) THEN
                Tray_HousingUsed := Tray_HousingUsed OR MASK[i];
                Tray_Misoriented := Tray_Misoriented + 1;
            END_IF
        END_FOR
    END_IF

    IF Run AND Fault = 0 THEN
        CASE Step OF
        0:  (* drawer in, tray at the robot *)
            want := FALSE;
            IF Drw_IsIn AND NOT Rwk_NestPresent THEN
                IF MotorPending THEN
                    want := NextMotor() = 0;
                ELSIF NOT RunOut THEN
                    want := NextHousing() = 0;
                END_IF
            END_IF
            IF NOT Drw_IsIn AND NOT Drw_IsOut THEN
                want := TRUE;     (* drawer left half way: bring it out *)
            END_IF
            IF want AND NOT Rob_InInfeedZone THEN
                TrayExchangeReq := TRUE;
                Step := 10;
            END_IF
        10: (* out to the operator, through the light curtain *)
            Drw_MoveOut := NOT Rob_InInfeedZone;
            IF Drw_IsOut THEN
                Drw_MoveOut := FALSE;
                Step := 20;
            ELSIF tmr.Ms > 8000 THEN
                Fault := 101;
            END_IF
        20: (* operator swaps the tray / places reworked parts, presses Tray loaded *)
            IF rLoaded.Q AND Drw_TrayPresent AND Safety_LcClear THEN
                Step := 30;
            END_IF
        30:
            Drw_MoveIn := NOT Rob_InInfeedZone;
            IF Drw_IsIn THEN
                Drw_MoveIn := FALSE;
                Tray_HousingUsed := 0;
                Tray_MotorUsed := 0;
                TrayExchangeReq := FALSE;
                Step := 0;
            ELSIF tmr.Ms > 8000 THEN
                Fault := 101;
            END_IF
        END_CASE
    ELSIF NOT Run THEN
        Drw_MoveIn := FALSE;
        Drw_MoveOut := FALSE;
    END_IF
END_FUNCTION_BLOCK


(* ------------------------------------------------------------------ *)
(* Robot cell, positions P1 (load + DMC + MES check-in) and P2          *)
(* (motor insertion, bearing and seal press-fit with the F/T sensor).  *)
(* One robot serves both positions, so one chain owns P1 and P2.       *)
(* ------------------------------------------------------------------ *)
FUNCTION_BLOCK FB_Robot
VAR_INPUT
    Run, Reset, Init : BOOL;
END_VAR
VAR_OUTPUT
    Fault   : INT;
    Step    : INT;
    Waiting : INT;   (* 0 no, 1 motor, 2 bearing presenter, 3 seal presenter, 4 MES *)
END_VAR
VAR
    tmr     : FB_StepTimer;
    mes     : FB_Mes;
    n1, n2  : INT;
    job     : INT;
    param   : INT;
    op      : INT;
    code    : INT;
    serial  : STRING;
    tries   : INT;
    mesType, mesOp, mesRes : INT;
    mesPos  : INT := 1;
    mesSerial : STRING;
END_VAR
    IF Init THEN
        Step := 0; Rob_Start := FALSE; Dmc_Trigger := FALSE;
    END_IF
    IF Reset AND Fault <> 0 THEN
        Fault := 0;
        Rob_Start := FALSE;
        Dmc_Trigger := FALSE;
        IF Step >= 20 AND Step < 30 THEN Step := 10; END_IF
        IF Step >= 30 AND Step < 40 THEN Step := 30; tries := 0; END_IF
    END_IF
    Rob_FaultReset := Reset;
    tmr(Step := Step, Run := Run AND Fault = 0);
    mes(Pos := mesPos, Start := Step = 35 OR Step = 45, TxType := mesType, Serial := mesSerial,
        Op := mesOp, Result := mesRes);
    n1 := NestAt(1);
    n2 := NestAt(2);
    Pos_Step[1] := Step;
    Pos_Step[2] := Step;

    IF Run AND Fault = 0 THEN
        IF Rob_Fault AND Step >= 20 AND Step < 30 THEN
            Fault := 103;
        END_IF
        CASE Step OF
        0:
            IF DwellActive AND NOT Pos_Done[1] THEN
                Step := 10;
            END_IF
        10: (* choose the next job: finish P2 first, then load P1 *)
            Waiting := 0;
            job := 0;
            IF Todo(n2, OP_INSERT) THEN
                IF Drw_IsIn AND NextMotor() > 0 AND Safety_LcClear THEN
                    job := 3; op := OP_INSERT; param := NextMotor();
                ELSE
                    Waiting := 1;
                END_IF
            ELSIF Todo(n2, OP_BEARING) THEN
                IF Fdr_BearingReady THEN job := 4; op := OP_BEARING; param := 0; ELSE Waiting := 2; END_IF
            ELSIF Todo(n2, OP_SEAL) THEN
                IF Fdr_SealReady THEN job := 5; op := OP_SEAL; param := 0; ELSE Waiting := 3; END_IF
            ELSIF Nest_Serial[n1] = '' AND NOT BitSet(Dial_NestOcc, 1) AND NOT RunOut
                  AND Drw_IsIn AND Safety_LcClear THEN
                IF Rwk_NestPresent THEN
                    job := 2; op := OP_LOAD; param := 0;
                ELSIF NextHousing() > 0 THEN
                    job := 1; op := OP_LOAD; param := NextHousing();
                END_IF
            END_IF
            IF job = 0 AND Waiting = 0 THEN
                (* nothing to do: the robot parks clear of the dial AND of the tray
                   zone, or the drawer can never go out for a tray exchange
                   (a robot stopped above the tray by a fault stayed there) *)
                IF Rob_ClearOfDial AND NOT Rob_InInfeedZone THEN
                    Step := 90;
                ELSE
                    job := 9; op := 0; param := 0;
                END_IF
            END_IF
            IF job <> 0 THEN
                Rob_JobNo := job;
                Rob_Param := param;
                Step := 20;
            END_IF
        20: (* handshake: start, wait for done *)
            IF NOT Rob_Done AND Rob_Ready THEN
                Rob_Start := TRUE;
                Step := 21;
            ELSIF tmr.Ms > 5000 THEN
                Fault := 103;
            END_IF
        21:
            IF Rob_Done AND Rob_JobEcho = job THEN
                code := Rob_Result;
                Rob_Start := FALSE;
                Step := 22;
            ELSIF tmr.Ms > 40000 THEN
                Fault := 104;
            END_IF
        22:
            IF code = 41 OR code = 51 THEN
                (* gripper lost the part / part not found: operator must look *)
                IF job = 1 THEN Tray_HousingUsed := Tray_HousingUsed OR MASK[param]; END_IF
                IF job = 3 THEN Tray_MotorUsed := Tray_MotorUsed OR MASK[param]; END_IF
                Fault := 105;
                Step := 10;
            ELSIF job = 1 OR job = 2 THEN
                IF job = 1 THEN Tray_HousingUsed := Tray_HousingUsed OR MASK[param]; END_IF
                tries := 0;
                Step := 30;
            ELSIF job = 9 THEN
                Step := 10;
            ELSE
                IF job = 3 THEN Tray_MotorUsed := Tray_MotorUsed OR MASK[param]; END_IF
                RecordOp(n2, op, code);
                mesType := TX_RESULT; mesPos := 2; mesSerial := Nest_Serial[n2];
                mesOp := op; mesRes := code;
                Step := 45;
            END_IF
        30: (* read the DMC on the housing at P1 *)
            IF NOT Dmc_Done THEN
                Dmc_Trigger := TRUE;
                Step := 31;
            END_IF
        31:
            IF Dmc_Done THEN
                Dmc_Trigger := FALSE;
                IF Dmc_Ok THEN
                    serial := Dmc_Code;
                    mesType := TX_CHECKIN; mesPos := 1; mesSerial := serial; mesOp := OP_LOAD; mesRes := 0;
                    Step := 35;
                ELSE
                    tries := tries + 1;
                    IF tries >= 2 THEN
                        Fault := 106;
                    ELSE
                        Step := 30;
                    END_IF
                END_IF
            ELSIF tmr.Ms > 2000 THEN
                Fault := 106;
            END_IF
        35: (* MES check-in: the MES returns the route for this serial *)
            Waiting := 4;
            IF mes.Done THEN
                Waiting := 0;
                Nest_Serial[n1] := serial;
                Nest_Rework[n1] := job = 2;
                Nest_Nok[n1] := FALSE;
                Nest_FailOp[n1] := 0;
                Nest_FailCode[n1] := 0;
                Nest_Done[n1] := OP_LOAD;
                IF mes.Status = 0 THEN
                    Nest_Route[n1] := mes.Route OR OP_LOAD;
                ELSE
                    (* unknown, duplicate or scrapped serial: straight to reject *)
                    Nest_Route[n1] := OP_LOAD;
                    Nest_Nok[n1] := TRUE;
                    Nest_FailOp[n1] := OP_LOAD;
                    Nest_FailCode[n1] := 100 + mes.Status;
                END_IF
                Step := 10;
            END_IF
        45: (* MES result for a P2 operation *)
            Waiting := 4;
            IF mes.Done THEN
                Waiting := 0;
                Step := 10;
            END_IF
        90:
            Pos_Done[1] := TRUE;
            Pos_Done[2] := TRUE;
            Pos_BusyMs[1] := PlcTime_ms - DwellStart_ms;
            Pos_BusyMs[2] := Pos_BusyMs[1];
            Step := 0;
        END_CASE
    END_IF
END_FUNCTION_BLOCK


(* ------------------------------------------------------------------ *)
(* P3: vision check of bearing and seal placement                       *)
(* ------------------------------------------------------------------ *)
FUNCTION_BLOCK FB_Vision
VAR_INPUT
    Run, Reset, Init : BOOL;
END_VAR
VAR_OUTPUT
    Fault : INT;
    Step  : INT;
END_VAR
VAR
    tmr  : FB_StepTimer;
    mes  : FB_Mes;
    n    : INT := 1;
    code : INT;
END_VAR
    IF Init THEN Step := 0; Vis_Trigger := FALSE; END_IF
    IF Reset AND Fault <> 0 THEN Fault := 0; Vis_Trigger := FALSE; Step := 0; END_IF
    tmr(Step := Step, Run := Run AND Fault = 0);
    mes(Pos := 3, Start := Step = 40, TxType := TX_RESULT, Serial := Nest_Serial[n], Op := OP_VISION, Result := code);
    Pos_Step[3] := Step;
    IF Run AND Fault = 0 THEN
        CASE Step OF
        0:
            IF DwellActive AND NOT Pos_Done[3] THEN
                n := NestAt(3);
                IF Todo(n, OP_VISION) THEN Step := 10; ELSE Step := 90; END_IF
            END_IF
        10:
            IF Vis_Ready AND NOT Vis_Done THEN
                Vis_Trigger := TRUE;
                Step := 11;
            ELSIF tmr.Ms > 3000 THEN
                Fault := 302;
            END_IF
        11:
            IF Vis_Done THEN
                IF Vis_Pass THEN code := 0; ELSE code := Vis_Code; END_IF
                Vis_Trigger := FALSE;
                RecordOp(n, OP_VISION, code);
                Step := 40;
            ELSIF tmr.Ms > 3000 THEN
                Vis_Trigger := FALSE;
                Fault := 301;
            END_IF
        40:
            IF mes.Done THEN Step := 90; END_IF
        90:
            Pos_Done[3] := TRUE;
            Pos_BusyMs[3] := PlcTime_ms - DwellStart_ms;
            Step := 0;
        END_CASE
    END_IF
END_FUNCTION_BLOCK


(* ------------------------------------------------------------------ *)
(* P4: cover pick-and-place (pneumatic) and 6-screw tightening          *)
(* ------------------------------------------------------------------ *)
FUNCTION_BLOCK FB_Screw
VAR_INPUT
    Run, Reset, Init : BOOL;
END_VAR
VAR_OUTPUT
    Fault : INT;
    Step  : INT;
    MagEmptyWait : BOOL;
END_VAR
VAR
    tmr   : FB_StepTimer;
    mes   : FB_Mes;
    n     : INT := 1;
    code  : INT;
    i     : INT;
    tries : INT;
END_VAR
    IF Init THEN Step := 0; Nr_Start := FALSE; END_IF
    IF Reset AND Fault <> 0 THEN
        Fault := 0;
        Nr_Start := FALSE;
        IF Step < 20 THEN
            (* cover handling restarts from the magazine *)
            Cov_Vac := FALSE; Cov_Z := FALSE; Step := 9;
        ELSIF Step < 30 THEN
            Step := 20;
        END_IF
    END_IF
    tmr(Step := Step, Run := Run AND Fault = 0);
    mes(Pos := 4, Start := Step = 40, TxType := TX_RESULT, Serial := Nest_Serial[n], Op := OP_SCREW, Result := code);
    Pos_Step[4] := Step;
    IF Run AND Fault = 0 THEN
        CASE Step OF
        0:
            IF DwellActive AND NOT Pos_Done[4] THEN
                n := NestAt(4);
                tries := 0;
                IF Todo(n, OP_SCREW) THEN Step := 9; ELSE Step := 90; END_IF
            END_IF
        9:  (* home the placer: lift up first, then slide back *)
            Cov_Z := FALSE;
            IF Cov_ZUp THEN Cov_X := FALSE; END_IF
            IF Cov_ZUp AND Cov_XRet THEN Step := 10;
            ELSIF tmr.Ms > 3000 THEN Fault := 403; END_IF
        10:
            MagEmptyWait := Cov_MagEmpty;
            IF NOT Cov_MagEmpty THEN
                Cov_Z := TRUE;
                Step := 11;
            END_IF
        11: (* down into the magazine, vacuum on *)
            IF Cov_ZDown THEN Cov_Vac := TRUE; Step := 12;
            ELSIF tmr.Ms > 2000 THEN Fault := 403; END_IF
        12:
            IF Cov_VacOk THEN
                Cov_Z := FALSE; Step := 13;
            ELSIF tmr.Ms > 1000 THEN
                Cov_Vac := FALSE;
                tries := tries + 1;
                IF tries >= 2 THEN Fault := 402; ELSE Step := 9; END_IF
            END_IF
        13:
            IF NOT Cov_VacOk THEN Fault := 402;
            ELSIF Cov_ZUp THEN Cov_X := TRUE; Step := 14;
            ELSIF tmr.Ms > 2000 THEN Fault := 403; END_IF
        14:
            IF NOT Cov_VacOk THEN Fault := 402;
            ELSIF Cov_XExt THEN Cov_Z := TRUE; Step := 15;
            ELSIF tmr.Ms > 2000 THEN Fault := 403; END_IF
        15:
            IF Cov_ZDown THEN Cov_Vac := FALSE; Step := 16;
            ELSIF tmr.Ms > 2000 THEN Fault := 403; END_IF
        16:
            IF NOT Cov_VacOk AND tmr.Ms >= 200 THEN Cov_Z := FALSE; Step := 17; END_IF
        17:
            IF Cov_ZUp THEN Cov_X := FALSE; Step := 20;
            ELSIF tmr.Ms > 2000 THEN Fault := 403; END_IF
        20: (* screwdriving system: 6x M4, star pattern, torque + angle monitored *)
            IF Nr_Ready AND NOT Nr_Done THEN
                Nr_Prog := 1;
                Nr_Start := TRUE;
                Step := 21;
            ELSIF tmr.Ms > 5000 THEN
                Fault := 405;
            END_IF
        21:
            IF Nr_Done THEN
                code := 0;
                IF NOT Nr_Ok THEN
                    code := 70;
                    FOR i := 6 TO 1 BY -1 DO
                        IF NOT BitSet(Nr_ScrewOkMask, i) THEN code := 70 + i; END_IF
                    END_FOR
                END_IF
                Nr_Start := FALSE;
                RecordOp(n, OP_SCREW, code);
                Step := 30;
            ELSIF tmr.Ms > 25000 THEN
                Fault := 404;
            END_IF
        30:
            IF Cov_XRet THEN Step := 40;
            ELSIF tmr.Ms > 2000 THEN Fault := 403; END_IF
        40:
            IF mes.Done THEN Step := 90; END_IF
        90:
            Pos_Done[4] := TRUE;
            Pos_BusyMs[4] := PlcTime_ms - DwellStart_ms;
            Step := 0;
        END_CASE
    END_IF
END_FUNCTION_BLOCK


(* ------------------------------------------------------------------ *)
(* P5: end-of-line actuator test                                        *)
(* ------------------------------------------------------------------ *)
FUNCTION_BLOCK FB_Eol
VAR_INPUT
    Run, Reset, Init : BOOL;
END_VAR
VAR_OUTPUT
    Fault : INT;
    Step  : INT;
END_VAR
VAR
    tmr  : FB_StepTimer;
    mes  : FB_Mes;
    n    : INT := 1;
    code : INT;
END_VAR
    IF Init THEN Step := 0; Eol_Start := FALSE; END_IF
    IF Reset AND Fault <> 0 THEN
        Fault := 0;
        Eol_Start := FALSE;
        IF Step >= 14 AND Step <= 15 THEN Step := 14; END_IF
    END_IF
    tmr(Step := Step, Run := Run AND Fault = 0);
    mes(Pos := 5, Start := Step = 40, TxType := TX_RESULT, Serial := Nest_Serial[n], Op := OP_EOL, Result := code);
    Pos_Step[5] := Step;
    IF Run AND Fault = 0 THEN
        CASE Step OF
        0:
            IF DwellActive AND NOT Pos_Done[5] THEN
                n := NestAt(5);
                IF Todo(n, OP_EOL) THEN Step := 10; ELSE Step := 90; END_IF
            END_IF
        10:
            Eol_Clamp := TRUE;
            IF Eol_Clamped THEN Eol_Plug := TRUE; Step := 12;
            ELSIF tmr.Ms > 2000 THEN Fault := 501; END_IF
        12:
            IF Eol_PlugIn THEN Step := 14;
            ELSIF tmr.Ms > 2000 THEN Fault := 502; END_IF
        14:
            (* wait longer than one test (12 s): after a stop or a dropout the tester
               may first finish the test it was running, whose result is discarded *)
            IF Eol_Ready AND NOT Eol_Done THEN Eol_Start := TRUE; Step := 15;
            ELSIF tmr.Ms > 15000 THEN Fault := 504; END_IF
        15:
            IF Eol_Done THEN
                IF Eol_Pass THEN code := 0; ELSE code := Eol_FailCode; END_IF
                Eol_Start := FALSE;
                RecordOp(n, OP_EOL, code);
                Eol_Plug := FALSE;
                Step := 16;
            ELSIF tmr.Ms > 30000 THEN
                Fault := 503;
            END_IF
        16:
            IF Eol_PlugOut THEN Eol_Clamp := FALSE; Step := 17;
            ELSIF tmr.Ms > 2000 THEN Fault := 502; END_IF
        17:
            IF Eol_Unclamped THEN Step := 40;
            ELSIF tmr.Ms > 2000 THEN Fault := 501; END_IF
        40:
            IF mes.Done THEN Step := 90; END_IF
        90:
            Pos_Done[5] := TRUE;
            Pos_BusyMs[5] := PlcTime_ms - DwellStart_ms;
            Step := 0;
        END_CASE
    END_IF
END_FUNCTION_BLOCK


(* ------------------------------------------------------------------ *)
(* P6: unload, sort good / reject, final MES record, counters          *)
(* ------------------------------------------------------------------ *)
FUNCTION_BLOCK FB_Unload
VAR_INPUT
    Run, Reset, Init : BOOL;
END_VAR
VAR_OUTPUT
    Fault   : INT;
    Step    : INT;
    Blocked : INT;   (* 0 no, 605 reject lane full, 606 good outfeed full *)
END_VAR
VAR
    tmr    : FB_StepTimer;
    mes    : FB_Mes;
    n      : INT := 1;
    good   : BOOL;
    rework : BOOL;
    serial : STRING;
    dest   : INT;
    seenEye: BOOL;
END_VAR
    IF Init THEN Step := 0; END_IF
    IF Reset AND Fault <> 0 THEN
        Fault := 0;
        IF Step = 11 AND NOT Unl_HasPart THEN Unl_Grip := FALSE; Unl_Z := FALSE; Step := 5; END_IF
    END_IF
    tmr(Step := Step, Run := Run AND Fault = 0);
    mes(Pos := 6, Start := Step = 40, TxType := TX_FINAL, Serial := serial, Op := 0, Result := dest);
    Pos_Step[6] := Step;
    IF Rej_Entry OR Out_Entry THEN seenEye := TRUE; END_IF
    IF Run AND Fault = 0 THEN
        CASE Step OF
        0:
            Blocked := 0;
            IF DwellActive AND NOT Pos_Done[6] THEN
                n := NestAt(6);
                IF Nest_Serial[n] <> '' THEN Step := 5; ELSE Step := 90; END_IF
            END_IF
        5:  (* good = every operation of the route done, no NOK *)
            good := NOT Nest_Nok[n] AND (Nest_Done[n] AND Nest_Route[n]) = Nest_Route[n];
            IF good AND Out_GoodFull THEN
                Blocked := 606;
            ELSIF NOT good AND Rej_LaneFull THEN
                Blocked := 605;
            ELSE
                Blocked := 0;
                Div_Reject := NOT good;
                Step := 6;
            END_IF
        6:
            IF (good AND Div_GoodPos) OR (NOT good AND Div_RejectPos) THEN Unl_Z := TRUE; Step := 10;
            ELSIF tmr.Ms > 2000 THEN Fault := 602; END_IF
        10:
            IF Unl_ZDown THEN Unl_Grip := TRUE; Step := 11;
            ELSIF tmr.Ms > 2000 THEN Fault := 601; END_IF
        11:
            IF tmr.Ms >= 300 THEN
                IF Unl_HasPart THEN Unl_Z := FALSE; Step := 12; ELSE Fault := 603; END_IF
            END_IF
        12:
            IF Unl_ZUp THEN Unl_X := TRUE; Step := 13;
            ELSIF tmr.Ms > 2000 THEN Fault := 601; END_IF
        13:
            IF Unl_XOut THEN Unl_Grip := FALSE; seenEye := FALSE; Step := 14;
            ELSIF tmr.Ms > 2000 THEN Fault := 602; END_IF
        14: (* the part must be seen entering its chute *)
            IF seenEye THEN
                serial := Nest_Serial[n];
                rework := Nest_Rework[n];
                IF good THEN dest := 1; ELSE dest := 2; END_IF
                TotalCount := TotalCount + 1;
                IF good THEN GoodCount := GoodCount + 1; ELSE RejectCount := RejectCount + 1; END_IF
                IF NOT rework THEN
                    FirstPassTotal := FirstPassTotal + 1;
                    IF good THEN FirstPassGood := FirstPassGood + 1; END_IF
                ELSIF good THEN
                    ReworkedGood := ReworkedGood + 1;
                END_IF
                Nest_Serial[n] := '';
                Nest_Route[n] := 0;
                Nest_Done[n] := 0;
                Nest_Nok[n] := FALSE;
                Nest_Rework[n] := FALSE;
                Unl_X := FALSE;
                Step := 15;
            ELSIF tmr.Ms > 2000 THEN
                Fault := 604;
            END_IF
        15:
            IF Unl_XIn THEN Step := 40;
            ELSIF tmr.Ms > 2000 THEN Fault := 602; END_IF
        40:
            IF mes.Done THEN Step := 90; END_IF
        90:
            Pos_Done[6] := TRUE;
            Pos_BusyMs[6] := PlcTime_ms - DwellStart_ms;
            Step := 0;
        END_CASE
    END_IF
END_FUNCTION_BLOCK


(* ------------------------------------------------------------------ *)
(* Rotary dial: unlock, index 60 deg, lock, move the tracking, check   *)
(* the nest sensors against the tracking.                              *)
(* ------------------------------------------------------------------ *)
FUNCTION_BLOCK FB_Dial
VAR_INPUT
    Run, Reset, Init : BOOL;
    Permit      : BOOL;   (* robot clear, tools home *)
    NoIndex     : BOOL;   (* cycle stop: finish the dwell but do not index *)
    ManualIndex : BOOL;   (* Manual: one index *)
END_VAR
VAR_OUTPUT
    Fault    : INT;
    Step     : INT;
    AllDone  : BOOL;
    DialEmpty: BOOL;
    CycleDone: BOOL;      (* pulse at the end of an index *)
    EmptyDwell : BOOL;    (* the dial was empty and nothing could be loaded *)
END_VAR
VAR
    tmr   : FB_StepTimer;
    p     : INT;
    occ, expected : BOOL;
    lastIndex_ms : DINT;
    manual : BOOL;
END_VAR
    IF Init THEN Step := 0; Dial_Index := FALSE; END_IF
    IF Reset AND Fault <> 0 THEN
        Fault := 0;
    END_IF
    tmr(Step := Step, Run := (Run OR manual) AND Fault = 0);
    CycleDone := FALSE;
    AllDone := TRUE;
    DialEmpty := TRUE;
    FOR p := 1 TO 6 DO
        AllDone := AllDone AND Pos_Done[p];
        DialEmpty := DialEmpty AND Nest_Serial[p] = '';
    END_FOR
    DwellActive := Step = 0 AND Dial_InPos AND Dial_PinIn AND NOT Dial_PinRetract;
    IF Dial_DriveFault THEN Fault := 204; END_IF
    (* the index drive moves only while the chain runs: after an E-stop or a fault
       in mid-index, power coming back must not finish the move behind the PLC's back.
       Steps 12/13 command it again on restart and count the index when it lands. *)
    IF NOT ((Run OR manual OR ManualIndex) AND Fault = 0) THEN Dial_Index := FALSE; END_IF

    IF (Run OR manual OR ManualIndex) AND Fault = 0 THEN
        CASE Step OF
        0:
            IF ManualIndex AND Permit THEN
                manual := TRUE;
                Step := 10;
            ELSIF Run AND AllDone AND Permit AND NOT NoIndex THEN
                IF NOT DialEmpty THEN
                    EmptyDwell := FALSE;
                    Step := 10;
                ELSIF tmr.Ms >= 1000 THEN
                    (* nothing on the dial and nothing loaded: starved, new dwell without index *)
                    FOR p := 1 TO 6 DO Pos_Done[p] := FALSE; END_FOR
                    DwellStart_ms := PlcTime_ms;
                    EmptyDwell := TRUE;
                    Step := 1;
                END_IF
            END_IF
        1:  (* restart the step timer for the next starved check *)
            Step := 0;
        10:
            IF NOT manual THEN
                LastCycleTime_ms := PlcTime_ms - lastIndex_ms;
                IF lastIndex_ms > 0 THEN
                    IF AvgCycleTime_ms = 0 THEN
                        AvgCycleTime_ms := LastCycleTime_ms;
                    ELSE
                        AvgCycleTime_ms := (AvgCycleTime_ms * 9 + LastCycleTime_ms) / 10;
                    END_IF
                END_IF
                lastIndex_ms := PlcTime_ms;
            END_IF
            Dial_PinRetract := TRUE;
            Step := 11;
        11:
            IF Dial_PinOut THEN Dial_Index := TRUE; Step := 12;
            ELSIF tmr.Ms > 1000 THEN Fault := 201; END_IF
        12:
            Dial_Index := TRUE;
            IF NOT Dial_InPos THEN Step := 13;
            ELSIF tmr.Ms > 1000 THEN Fault := 202; END_IF
        13:
            IF NOT Dial_InPos THEN Dial_Index := TRUE; END_IF
            IF Dial_InPos THEN
                Dial_Index := FALSE;
                Dial_PinRetract := FALSE;
                DialIdx := (DialIdx + 1) MOD 6;
                Step := 14;
            ELSIF tmr.Ms > 3000 THEN
                Fault := 202;
            END_IF
        14:
            IF Dial_PinIn THEN Step := 15;
            ELSIF tmr.Ms > 1000 THEN Fault := 203; END_IF
        15: (* tracking check: nest sensors must match the data *)
            FOR p := 1 TO 6 DO
                occ := BitSet(Dial_NestOcc, p);
                expected := Nest_Serial[NestAt(p)] <> '';
                IF occ AND NOT expected AND Fault = 0 THEN Fault := 205; END_IF
                IF expected AND NOT occ AND Fault = 0 THEN
                    (* part lost on the dial: the data goes, the MES keeps the record *)
                    Fault := 206;
                    Nest_Serial[NestAt(p)] := '';
                END_IF
            END_FOR
            IF Fault = 0 THEN
                FOR p := 1 TO 6 DO Pos_Done[p] := FALSE; END_FOR
                DwellStart_ms := PlcTime_ms;
                CycleDone := TRUE;
                manual := FALSE;
                Step := 0;
            END_IF
        END_CASE
    END_IF
END_FUNCTION_BLOCK
