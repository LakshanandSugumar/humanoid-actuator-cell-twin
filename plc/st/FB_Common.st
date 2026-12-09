(* Helpers shared by the station blocks: part tracking on the dial, the MES
   handshake, operation results and the alarm table. *)

(* Nest number currently at station position Pos (1..6). The dial has turned
   DialIdx stations: nest n sits at position ((n - 1 + DialIdx) MOD 6) + 1. *)
FUNCTION NestAt : INT
VAR_INPUT
    Pos : INT;
END_VAR
    NestAt := ((Pos - 1 - DialIdx + 12) MOD 6) + 1;
END_FUNCTION


FUNCTION BitSet : BOOL
VAR_INPUT
    W   : INT;
    Bit : INT;   (* 1-based *)
END_VAR
    BitSet := (W AND MASK[Bit]) <> 0;
END_FUNCTION


(* TRUE when the part in Nest still needs operation Op. A NOK part gets no
   more operations: it goes straight to the reject lane at P6. *)
FUNCTION Todo : BOOL
VAR_INPUT
    Nest : INT;
    Op   : INT;
END_VAR
    Todo := Nest_Serial[Nest] <> '' AND NOT Nest_Nok[Nest]
            AND (Nest_Route[Nest] AND Op) <> 0 AND (Nest_Done[Nest] AND Op) = 0;
END_FUNCTION


FUNCTION OpIndex : INT
VAR_INPUT
    Op : INT;
END_VAR
VAR
    i : INT;
END_VAR
    OpIndex := 1;
    FOR i := 1 TO 7 DO
        IF MASK[i] = Op THEN
            OpIndex := i;
        END_IF
    END_FOR
END_FUNCTION


(* Book an operation result on the nest and keep the consecutive-NOK count
   per operation (a quality gate: NOK_LIMIT in a row stops the cell). *)
FUNCTION RecordOp : BOOL
VAR_INPUT
    Nest : INT;
    Op   : INT;
    Code : INT;   (* 0 = OK *)
END_VAR
VAR
    k : INT;
END_VAR
    k := OpIndex(Op);
    IF Code = 0 THEN
        Nest_Done[Nest] := Nest_Done[Nest] OR Op;
        NokStreak[k] := 0;
    ELSE
        Nest_Nok[Nest] := TRUE;
        Nest_FailOp[Nest] := Op;
        Nest_FailCode[Nest] := Code;
        NokStreak[k] := NokStreak[k] + 1;
    END_IF
    RecordOp := Code = 0;
END_FUNCTION


(* One MES transaction on the channel of station position Pos.
   Start is a level; Done stays TRUE until Start drops. The PLC never
   releases a part whose record the MES has not acknowledged ("no record,
   no release"), so a dead MES stops the cell instead of losing data. *)
FUNCTION_BLOCK FB_Mes
VAR_INPUT
    Pos    : INT;
    Start  : BOOL;
    TxType : INT;
    Serial : STRING;
    Op     : INT;
    Result : INT;
END_VAR
VAR_OUTPUT
    Done    : BOOL;
    Waiting : BOOL;   (* no answer for 2 s *)
    Route   : INT;
    Status  : INT;
END_VAR
VAR
    st    : INT;
    tWait : TON;
END_VAR
    IF NOT Start THEN
        IF st = 1 THEN
            Mes_Req[Pos] := FALSE;
        END_IF
        st := 0;
        Done := FALSE;
    END_IF
    CASE st OF
    0:
        IF Start AND NOT Mes_Ack[Pos] THEN
            Mes_Type[Pos] := TxType;
            Mes_Serial[Pos] := Serial;
            Mes_Op[Pos] := Op;
            Mes_Result[Pos] := Result;
            Mes_Req[Pos] := TRUE;
            st := 1;
        END_IF
    1:
        IF Mes_Ack[Pos] THEN
            Route := Mes_Route[Pos];
            Status := Mes_Status[Pos];
            Mes_Req[Pos] := FALSE;
            Done := TRUE;
            st := 2;
        END_IF
    END_CASE
    tWait(IN := st = 1, PT := T#2s);
    Waiting := tWait.Q;
END_FUNCTION_BLOCK


(* Step chain bookkeeping: time in the active step, reset on every change
   and while the chain is paused. *)
FUNCTION_BLOCK FB_StepTimer
VAR_INPUT
    Step : INT;
    Run  : BOOL;
END_VAR
VAR_OUTPUT
    Ms : DINT;
END_VAR
VAR
    last : INT := -1;
    t    : TON;
END_VAR
    IF Step <> last OR NOT Run THEN
        t(IN := FALSE);
        last := Step;
    END_IF
    t(IN := Run, PT := T#1h);
    Ms := t.ET;
END_FUNCTION_BLOCK


(* Alarm table: Alarm_Request[i] is written every scan. An alarm becomes
   active on request, stays until it is no longer requested AND acknowledged. *)
FUNCTION_BLOCK FB_Alarms
VAR_INPUT
    Ack : BOOL;
END_VAR
VAR
    i : INT;
    nActive, nUnacked : INT;
END_VAR
    nActive := 0;
    nUnacked := 0;
    FOR i := 1 TO ALARM_COUNT DO
        IF Alarm_Request[i] AND NOT Alarm_Active[i] THEN
            Alarm_Active[i] := TRUE;
            Alarm_Unacked[i] := TRUE;
            Alarm_RaisedAt_ms[i] := PlcTime_ms;
        END_IF
        IF Ack OR (Alarm_Class[i] = 0 AND NOT Alarm_Request[i]) THEN
            Alarm_Unacked[i] := FALSE;
        END_IF
        IF Alarm_Active[i] AND NOT Alarm_Request[i] AND NOT Alarm_Unacked[i] THEN
            Alarm_Active[i] := FALSE;
        END_IF
        IF Alarm_Active[i] THEN nActive := nActive + 1; END_IF
        IF Alarm_Unacked[i] THEN nUnacked := nUnacked + 1; END_IF
    END_FOR
    Alarm_ActiveCount := nActive;
    Alarm_UnackedCount := nUnacked;
END_FUNCTION_BLOCK


FUNCTION SetAlarm : BOOL
VAR_INPUT
    Code : INT;
    Req  : BOOL;
END_VAR
VAR
    i : INT;
END_VAR
    IF Req AND Code <> 0 THEN
        FOR i := 1 TO ALARM_COUNT DO
            IF Alarm_Code[i] = Code THEN
                Alarm_Request[i] := TRUE;
            END_IF
        END_FOR
    END_IF
    SetAlarm := Req;
END_FUNCTION
