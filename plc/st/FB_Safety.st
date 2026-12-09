(* Safety functions of the cell, written after the PLCopen Safety function
   blocks (SF_Equivalent, SF_EmergencyStop, SF_ESPE, SF_EDM, SF_SafetyRequest).

   IMPORTANT: this is a functional model that runs on a standard PLC so the
   behaviour can be simulated and tested. On a real machine the same logic runs
   on a fail-safe PLC or a configurable safety relay with safety-rated
   dual-channel inputs, and the speed and separation monitoring runs in the
   robot's own safety controller. The standard PLC only reads the safety status
   for diagnostics. See docs/03_safety.md for the risk assessment and the
   required performance levels. *)

(* Two NC channels that must agree. A discrepancy longer than DiscTime latches
   Error, which clears only after BOTH channels have been FALSE (a full
   actuation of the device), so a single welded or shorted contact is found
   at the next demand. *)
FUNCTION_BLOCK FB_DualChannel
VAR_INPUT
    Ch1, Ch2 : BOOL;
    DiscTime : TIME := T#200ms;
END_VAR
VAR_OUTPUT
    Ok    : BOOL;  (* both channels TRUE and no discrepancy error *)
    Error : BOOL;
END_VAR
VAR
    tDisc : TON;
END_VAR
    tDisc(IN := Ch1 XOR Ch2, PT := DiscTime);
    IF tDisc.Q THEN
        Error := TRUE;
    END_IF
    IF Error AND NOT Ch1 AND NOT Ch2 THEN
        Error := FALSE;
    END_IF
    Ok := Ch1 AND Ch2 AND NOT Error;
END_FUNCTION_BLOCK


(* Latching safety demand with manual reset (restart interlock).
   Out drops as soon as the input drops (stop category 0) and comes back only
   after the input is healthy again AND a valid reset: the reset button must
   be pressed for 50 ms .. 5 s and the reset happens on RELEASE, so a stuck
   or bridged button can never reset (ISO 13849-1 5.2.2). *)
FUNCTION_BLOCK FB_SafetyLatch
VAR_INPUT
    InOk     : BOOL;
    ResetBtn : BOOL;
END_VAR
VAR_OUTPUT
    Out          : BOOL;
    ResetNeeded  : BOOL;  (* input healthy, waiting for reset *)
END_VAR
VAR
    latched   : BOOL := TRUE;   (* power-up needs a reset too *)
    tPress    : TON;
    fRelease  : F_TRIG;
    pressedMs : TIME;
END_VAR
    tPress(IN := ResetBtn, PT := T#10s);
    IF ResetBtn THEN
        pressedMs := tPress.ET;
    END_IF
    fRelease(CLK := ResetBtn);
    IF NOT InOk THEN
        latched := TRUE;
    ELSIF latched AND fRelease.Q AND pressedMs >= T#50ms AND pressedMs <= T#5s THEN
        latched := FALSE;
    END_IF
    Out := InOk AND NOT latched;
    ResetNeeded := InOk AND latched;
END_FUNCTION_BLOCK


(* External device monitoring of the two safety contactors K1/K2.
   Feedback_Off is the series NC mirror contacts: TRUE only when both
   contactors have dropped out. *)
FUNCTION_BLOCK FB_EDM
VAR_INPUT
    Enable       : BOOL;   (* safety chain healthy, power wanted *)
    Feedback_Off : BOOL;
    Reset        : BOOL;   (* valid reset pulse *)
    MonTime      : TIME := T#200ms;
END_VAR
VAR_OUTPUT
    Out     : BOOL;   (* coil drive for K1/K2 *)
    PowerOn : BOOL;   (* output on AND contactors confirmed pulled in *)
    Error   : BOOL;   (* welded or failed contactor, latched *)
END_VAR
VAR
    tPullIn  : TON;
    tDropOut : TON;
END_VAR
    (* a contactor that is still closed when we want to switch on is welded *)
    IF Enable AND NOT Out AND NOT Feedback_Off THEN
        Error := TRUE;
    END_IF
    tPullIn(IN := Out AND Feedback_Off, PT := MonTime);
    tDropOut(IN := NOT Out AND NOT Feedback_Off, PT := MonTime);
    IF tPullIn.Q OR tDropOut.Q THEN
        Error := TRUE;
    END_IF
    IF Error AND Reset AND Feedback_Off THEN
        Error := FALSE;
    END_IF
    Out := Enable AND NOT Error;
    PowerOn := Out AND NOT Feedback_Off;
END_FUNCTION_BLOCK


(* The cell's safety logic.

   SF1  E-stops ES1 / ES2 (dual channel, restart interlock)      -> stop cat. 1, K1/K2 off
   SF2  Rear doors DR1 / DR2 (dual channel, restart interlock)   -> stop cat. 1, K1/K2 off
   SF3  Tray-load light curtain (type 4 ESPE):
          drawer drive gets STO whenever the curtain is interrupted;
          if the robot is in the tray zone or the drawer is moving when the
          curtain is interrupted, the cell trips (cat. 1, reset needed).
   SF4  Speed and separation monitoring with a safety laser scanner:
          warning field  -> safely limited speed (SLS) request to the robot
          protective field -> protective stop SS2, automatic restart 1 s after
          the field is clear (collaborative operation, no reset needed)
   SF5  EDM of K1/K2.
   SF6  Plausibility of the robot's response: SLS confirmed within 500 ms,
          standstill within 1 s of an SS2 request, else escalate to cat. 1. *)
FUNCTION_BLOCK FB_CellSafety
VAR_INPUT
    ES1_Ch1, ES1_Ch2, ES2_Ch1, ES2_Ch2 : BOOL;
    DR1_Ch1, DR1_Ch2, DR2_Ch1, DR2_Ch2 : BOOL;
    LC_1, LC_2       : BOOL;
    Prot_1, Prot_2   : BOOL;
    Warn_1, Warn_2   : BOOL;
    K1K2_Off         : BOOL;
    ResetBtn         : BOOL;
    RobInInfeedZone  : BOOL;
    DrawerMoving     : BOOL;
    RobSlsActive     : BOOL;
    RobStandstill    : BOOL;
    ManualMode       : BOOL;   (* manual: robot always at reduced speed *)
END_VAR
VAR_OUTPUT
    K1K2_Enable  : BOOL;
    PowerOn      : BOOL;
    RobEStopOk   : BOOL;
    RobProtStopOk: BOOL;
    RobSlsReq    : BOOL;
    DrawerStoOff : BOOL;
    EStopOk, DoorsOk, LcClear, LcTrip, ProtClear, WarnClear, ResetNeeded, RobotPaused : BOOL;
    Alm_ES1, Alm_ES2, Alm_ESDisc, Alm_DR1, Alm_DR2, Alm_DRDisc : BOOL;
    Alm_LcTrip, Alm_LcDisc, Alm_ScDisc, Alm_Edm, Alm_SlsFb, Alm_SS2 : BOOL;
END_VAR
VAR
    es1, es2, dr1, dr2, lc, prot, warn : FB_DualChannel;
    esLatch, drLatch, lcLatch : FB_SafetyLatch;
    edm      : FB_EDM;
    rReset   : F_TRIG;
    tProtClr : TON;
    tSls     : TON;
    tSS2     : TON;
    lcDemand : BOOL;
    escalate : BOOL;
END_VAR
    es1(Ch1 := ES1_Ch1, Ch2 := ES1_Ch2);
    es2(Ch1 := ES2_Ch1, Ch2 := ES2_Ch2);
    dr1(Ch1 := DR1_Ch1, Ch2 := DR1_Ch2);
    dr2(Ch1 := DR2_Ch1, Ch2 := DR2_Ch2);
    lc(Ch1 := LC_1, Ch2 := LC_2, DiscTime := T#100ms);
    prot(Ch1 := Prot_1, Ch2 := Prot_2, DiscTime := T#100ms);
    warn(Ch1 := Warn_1, Ch2 := Warn_2, DiscTime := T#100ms);
    rReset(CLK := ResetBtn);

    (* SF6: the robot must confirm SLS and reach standstill in time
       (evaluated on last scan's outputs, before the latches) *)
    tSls(IN := RobSlsReq AND NOT RobSlsActive AND RobEStopOk, PT := T#500ms);
    tSS2(IN := NOT RobProtStopOk AND NOT RobStandstill AND RobEStopOk, PT := T#1s);
    IF tSls.Q THEN
        Alm_SlsFb := TRUE;
        escalate := TRUE;
    END_IF
    IF tSS2.Q THEN
        Alm_SS2 := TRUE;
        escalate := TRUE;
    END_IF
    IF escalate AND rReset.Q AND NOT tSls.IN AND NOT tSS2.IN THEN
        escalate := FALSE;
        Alm_SlsFb := FALSE;
        Alm_SS2 := FALSE;
    END_IF

    (* SF6 escalation feeds the E-stop latch: SLS or SS2 not honoured is
       treated like an E-stop and needs a reset. *)
    esLatch(InOk := es1.Ok AND es2.Ok AND NOT escalate, ResetBtn := ResetBtn);
    drLatch(InOk := dr1.Ok AND dr2.Ok, ResetBtn := ResetBtn);

    (* SF3: the curtain only trips the cell when there is a hazard behind it *)
    LcClear := lc.Ok;
    lcDemand := NOT lc.Ok AND (RobInInfeedZone OR DrawerMoving);
    IF lcDemand THEN
        LcTrip := TRUE;
    END_IF
    lcLatch(InOk := NOT LcTrip OR lc.Ok, ResetBtn := ResetBtn);
    IF LcTrip AND lc.Ok AND NOT lcLatch.ResetNeeded AND lcLatch.Out THEN
        LcTrip := FALSE;
    END_IF

    EStopOk := esLatch.Out;
    DoorsOk := drLatch.Out;

    edm(Enable := EStopOk AND DoorsOk AND NOT LcTrip, Feedback_Off := K1K2_Off, Reset := rReset.Q);
    K1K2_Enable := edm.Out;
    PowerOn := edm.PowerOn;
    RobEStopOk := EStopOk AND DoorsOk AND NOT LcTrip AND NOT edm.Error;
    DrawerStoOff := PowerOn AND lc.Ok;

    (* SF4: speed and separation monitoring *)
    ProtClear := prot.Ok;
    WarnClear := warn.Ok;
    tProtClr(IN := prot.Ok, PT := T#1s);
    RobProtStopOk := tProtClr.Q;
    RobotPaused := NOT tProtClr.Q;
    RobSlsReq := NOT warn.Ok OR NOT prot.Ok OR ManualMode;

    ResetNeeded := esLatch.ResetNeeded OR drLatch.ResetNeeded OR lcLatch.ResetNeeded OR edm.Error
                   OR (escalate AND NOT tSls.IN AND NOT tSS2.IN);

    Alm_ES1 := NOT es1.Ok;
    Alm_ES2 := NOT es2.Ok;
    Alm_ESDisc := es1.Error OR es2.Error;
    Alm_DR1 := NOT dr1.Ok;
    Alm_DR2 := NOT dr2.Ok;
    Alm_DRDisc := dr1.Error OR dr2.Error;
    Alm_LcTrip := LcTrip;
    Alm_LcDisc := lc.Error;
    Alm_ScDisc := prot.Error OR warn.Error;
    Alm_Edm := edm.Error;
END_FUNCTION_BLOCK
