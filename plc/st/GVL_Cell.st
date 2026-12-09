(* Cell-level data: HMI interface, part tracking on the dial, MES handshake,
   alarms and production data. On a target PLC these become global data
   blocks / a GVL published over OPC UA through the symbol configuration.
   Every tag here is exposed on the OPC UA server (python/cell/runner.py);
   the HMI may only write HMI_* tags and the MES only Mes_Ack / Mes_Route /
   Mes_Status / Mes_Heartbeat. *)

VAR_GLOBAL CONSTANT
    MODE_AUTO   : INT := 1;
    MODE_MANUAL : INT := 2;

    (* PackML-style unit states (ISA-TR88.00.02 names, reduced set) *)
    ST_STOPPED   : INT := 0;
    ST_STARTING  : INT := 1;   (* warning horn, then EXECUTE *)
    ST_EXECUTE   : INT := 2;
    ST_SUSPENDED : INT := 3;   (* starved (no parts) or blocked (outfeed / reject lane full) *)
    ST_STOPPING  : INT := 4;   (* cycle stop: finish the dwell, then STOPPED *)
    ST_ABORTED   : INT := 5;   (* safety stop or equipment fault: Reset needed *)

    (* Operations, as bits of the route the MES gives each serial *)
    OP_LOAD    : INT := 1;
    OP_INSERT  : INT := 2;
    OP_BEARING : INT := 4;
    OP_SEAL    : INT := 8;
    OP_VISION  : INT := 16;
    OP_SCREW   : INT := 32;
    OP_EOL     : INT := 64;
    ROUTE_FULL : INT := 127;

    NESTS : INT := 6;
    MASK  : ARRAY[1..16] OF INT := [1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32767];

    (* MES transaction types *)
    TX_CHECKIN : INT := 1;    (* P1: serial read, ask for the route *)
    TX_RESULT  : INT := 2;    (* operation finished: result code *)
    TX_FINAL   : INT := 3;    (* P6: unloaded, destination 1 good / 2 reject *)

    ALARM_COUNT : INT := 64;
    NOK_LIMIT   : INT := 3;    (* consecutive NOK at one operation stops the cell *)
END_VAR

VAR_GLOBAL
    (* ---------------- HMI commands (written by the HMI, pulses cleared by the PLC) ---------------- *)
    HMI_ModeReq        : INT := 1;
    HMI_Cmd_Start      : BOOL;
    HMI_Cmd_Stop       : BOOL;
    HMI_Cmd_Reset      : BOOL;   (* fault reset + alarm acknowledge; safety reset is PB_Reset only *)
    HMI_Cmd_Ack        : BOOL;
    HMI_Cmd_RunOut     : BOOL;   (* level: load no new parts, empty the dial *)
    HMI_Cmd_CountReset : BOOL;
    HMI_Cmd_Home       : BOOL;   (* Manual: send everything home *)
    HMI_Jog_Index      : BOOL;   (* Manual: index the dial one station *)
    HMI_Jog_CovX, HMI_Jog_CovZ, HMI_Jog_CovVac : BOOL;    (* toggles *)
    HMI_Jog_EolClamp, HMI_Jog_EolPlug : BOOL;
    HMI_Jog_UnlX, HMI_Jog_UnlZ, HMI_Jog_UnlGrip, HMI_Jog_Div : BOOL;
    HMI_Jog_DrawerIn, HMI_Jog_DrawerOut : BOOL;          (* hold-to-run *)

    (* ---------------- state ---------------- *)
    CellState  : INT;
    CellMode   : INT := 1;
    PlcTime_ms : DINT;
    ScanMs     : DINT := 10;     (* task cycle, set by the runtime *)
    DwellActive   : BOOL;        (* dial locked in position: stations may work *)
    DwellStart_ms : DINT;
    AllHome    : BOOL;
    Starved, Blocked : BOOL;
    RunOut     : BOOL;
    StateText  : STRING;

    (* manual interlocks, TRUE = move allowed *)
    Ilk_Index, Ilk_CovX, Ilk_CovZ, Ilk_EolClamp, Ilk_EolPlug, Ilk_UnlX, Ilk_UnlZ, Ilk_Drawer : BOOL;

    (* ---------------- part tracking: data travels with the nest ---------------- *)
    DialIdx      : INT;                          (* number of indexes MOD 6 *)
    Nest_Serial  : ARRAY[1..6] OF STRING;        (* '' = empty nest *)
    Nest_Route   : ARRAY[1..6] OF INT;           (* operations to perform *)
    Nest_Done    : ARRAY[1..6] OF INT;           (* operations done OK *)
    Nest_Nok     : ARRAY[1..6] OF BOOL;
    Nest_FailOp  : ARRAY[1..6] OF INT;
    Nest_FailCode: ARRAY[1..6] OF INT;
    Nest_Rework  : ARRAY[1..6] OF BOOL;          (* re-entered after rework *)
    Pos_Done     : ARRAY[1..6] OF BOOL;          (* station finished in this dwell *)
    Pos_Step     : ARRAY[1..6] OF INT;           (* active step per position (P1/P2 share the robot) *)
    Pos_BusyMs   : ARRAY[1..6] OF DINT;          (* busy time of each station in the last dwell *)
    Dmc_Code     : STRING;                       (* DMC reader result string (reader data block) *)

    (* ---------------- MES handshake, one channel per station position ---------------- *)
    Mes_Req    : ARRAY[1..6] OF BOOL;     (* PLC: transaction pending *)
    Mes_Type   : ARRAY[1..6] OF INT;
    Mes_Serial : ARRAY[1..6] OF STRING;
    Mes_Op     : ARRAY[1..6] OF INT;
    Mes_Result : ARRAY[1..6] OF INT;      (* 0 OK, else fail code; for TX_FINAL 1 good / 2 reject *)
    Mes_Ack    : ARRAY[1..6] OF BOOL;     (* MES: done (held until Mes_Req drops) *)
    Mes_Route  : ARRAY[1..6] OF INT;      (* MES: route answer to a check-in *)
    Mes_Status : ARRAY[1..6] OF INT;      (* MES: 0 OK, 1 unknown/blocked serial, 2 scrap *)
    Mes_Online : BOOL;                    (* MES heartbeat seen within 2 s *)
    Mes_Heartbeat : DINT;                 (* MES increments it *)

    (* ---------------- tray / infeed ---------------- *)
    Tray_HousingUsed : INT;
    Tray_MotorUsed   : INT;
    Tray_Misoriented : DINT;              (* housings skipped for orientation *)
    TrayExchangeReq  : BOOL;

    (* ---------------- production data ---------------- *)
    TotalCount, GoodCount, RejectCount : DINT;
    FirstPassTotal, FirstPassGood      : DINT;
    ReworkedGood   : DINT;
    LastCycleTime_ms : DINT;
    AvgCycleTime_ms  : DINT;
    IdealCycleTime_ms: DINT := 18000;
    PlannedTime_s, RunTime_s, DownTime_s, StarvedTime_s, BlockedTime_s : REAL;
    OEE_Availability, OEE_Performance, OEE_Quality, OEE, FPY : REAL;
    NokStreak : ARRAY[1..7] OF INT;       (* consecutive NOK per operation bit index *)

    (* ---------------- faults ---------------- *)
    ActiveFaultCode : INT;                (* first-out *)
    FaultReq        : INT;                (* station faults request this scan *)

    (* ---------------- safety diagnostics (decision is in FB_CellSafety) ---------------- *)
    Safety_EStopOk, Safety_DoorsOk, Safety_LcClear, Safety_LcTrip : BOOL;
    Safety_ProtClear, Safety_WarnClear, Safety_PowerOn, Safety_ResetNeeded : BOOL;
    Safety_SlsReq, Safety_RobotPaused : BOOL;

    (* ---------------- alarm table ---------------- *)
    Alarm_Code    : ARRAY[1..64] OF INT := [
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
        11, 12, 13, 14, 15, 16, 20, 21, 22, 23,
        24, 25, 101, 102, 103, 104, 105, 106, 107, 201,
        202, 203, 204, 205, 206, 207, 301, 302, 401, 402,
        403, 404, 405, 501, 502, 503, 504, 601, 602, 603,
        604, 605, 606, 17, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0];
    (* 0 info (clears itself), 1 warning (needs ack), 2 fault (stops the cell, needs reset) *)
    Alarm_Class   : ARRAY[1..64] OF INT := [
        2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
        2, 2, 1, 0, 0, 0, 2, 0, 2, 1,
        0, 2, 2, 0, 2, 2, 2, 2, 2, 2,
        2, 2, 2, 2, 2, 2, 2, 2, 1, 2,
        2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
        2, 1, 1, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0];
    Alarm_Request : ARRAY[1..64] OF BOOL;
    Alarm_Active  : ARRAY[1..64] OF BOOL;
    Alarm_Unacked : ARRAY[1..64] OF BOOL;
    Alarm_RaisedAt_ms : ARRAY[1..64] OF DINT;
    Alarm_ActiveCount, Alarm_UnackedCount : INT;
END_VAR
