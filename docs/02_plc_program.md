# 2. PLC program

The control program is plain IEC 61131-3 Structured Text in `plc/st/`. It runs
in this repo on `python/stplc`, a small ST compiler and scan-cycle runtime
(10 ms task, ~0.26 ms per scan on a laptop core). Nothing in it is tied to one
vendor, so it can be ported to any IEC 61131-3 runtime; only the I/O mapping
(`GVL_IO.st`, generated) changes.

| File | Contents |
| --- | --- |
| `GVL_IO.st` | 111 I/O points, generated from `python/plant/io_map.py` by `tools/gen_io.py` (also writes `docs/io_list.csv`) |
| `GVL_Cell.st` | constants, HMI tags, unit state, dial tracking arrays, MES handshake arrays, production data, alarm table |
| `FB_Safety.st` | `FB_DualChannel`, `FB_SafetyLatch`, `FB_EDM`, `FB_CellSafety` (SF1–SF6, see [03_safety.md](03_safety.md)) |
| `FB_Common.st` | tracking helpers (`NestAt`, `Todo`, `RecordOp`), `FB_Mes`, `FB_StepTimer`, `FB_Alarms`, `SetAlarm` |
| `FB_Stations.st` | `FB_Infeed`, `FB_Robot` (P1 + P2), `FB_Vision`, `FB_Screw`, `FB_Eol`, `FB_Unload`, `FB_Dial` |
| `PRG_Main.st` | commands, safety wiring, unit state machine, station calls, manual jogs with interlocks, OEE |

## Unit states and modes

Reduced PackML (ISA-TR88.00.02 names):

```
 STOPPED --Start--> STARTING (horn 2 s) --> EXECUTE <--> SUSPENDED (starved / blocked)
    ^                                         |
    |                                    Cycle stop
    +------------- STOPPING (finish the dwell) <-+
 any state --safety stop / equipment fault--> ABORTED --Reset (healthy)--> STOPPED
```

* **Auto**: stations run their step chains, the dial indexes when every
  station reports done. *Cycle stop* finishes the current dwell; *Run-out*
  stops loading and empties the dial.
* **Manual**: jog buttons per actuator, each behind an interlock (`Ilk_*`):
  no dial index with the lock pin in or the robot inside the dial zone, no
  press with an open guard, robot always at reduced speed. Mode changes are
  refused while the cell is running (alarm 24).
* Start is refused (alarm 21) unless mode, safety power, air, faults and the
  MES link are all OK.

## Part tracking on the dial

The dial has six nests that move; the stations are fixed. The PLC keeps one
record per nest (`Nest_Serial`, `Nest_Route`, `Nest_Done`, `Nest_Nok`,
`Nest_FailOp`, `Nest_FailCode`, `Nest_Rework`) and finds the nest under a
station with

```
nest(p) = ((p - 1 - DialIdx + 12) MOD 6) + 1
```

so an index only increments `DialIdx`; no data is copied. Every index is
checked against the nest part-present sensors: a part where the record says
empty raises 205, a missing part raises 206 and clears the record.

A station works only when `Todo(route, done, op)` is true: the MES route has
the operation's bit and it is not done yet. A NOK result sets `Nest_Nok` and
stops all later operations for that part, so it goes straight to the reject
lane at P6. Three NOK in a row at one operation stop the cell (alarm 25): a
process problem should not scrap a whole tray.

Operation bits: LOAD 1, INSERT 2, BEARING 4, SEAL 8, VISION 16, SCREW 32,
EOL 64 (full route 127).

## MES handshake and traceability

Each dial position has its own handshake channel (`Mes_Req/Ack/Type/Serial/
Op/Result/Route/Status`) so stations never wait for each other. Transactions:

| Type | Sent by | Payload | Answer |
| --- | --- | --- | --- |
| `TX_CHECKIN` (1) | P1 after the DMC read | serial | route + status (new part, rework, refused) |
| `TX_RESULT` (2) | every station | op + result code | ack |
| `TX_FINAL` (3) | P6 | destination good / reject | ack |

Rule: **no record, no release.** A station does not report done until the MES
acknowledged its result, and P6 does not open the outfeed until the final
record is stored. If the MES heartbeat stops, the cell finishes nothing new
(alarm 22), and a transaction that is not answered in 2 s raises 23.

The MES (`python/mes/service.py`) stores every part, operation result,
measured curve summary, alarm and state change in SQLite. For a reworked
part it returns a reduced route:

| Failed at | Route after rework |
| --- | --- |
| insert, bearing, seal, vision | vision + screw + EOL |
| screw | screw + EOL |
| EOL | EOL |

## Alarms

64 alarm slots with a class each: 0 info (clears itself), 1 warning, 2 fault
(stops the cell, needs Acknowledge + Reset). The HMI shows the first-out
alarm on top. Codes: 1–16 safety, 17–25 process and MES, 1xx infeed/robot,
2xx dial, 3xx vision, 4xx cover + screws, 5xx EOL, 6xx unload. Screw NOK
results use their own codes (71–76) so they never collide with alarm 401–406.

## OEE and first-pass yield

* Availability = run time / (run time + down time); starved or blocked time
  is counted separately and not charged to availability.
* Performance = (parts × ideal cycle 18 s) / run time.
* Quality = good / total.
* OEE = A × P × Q. FPY = parts good without rework / parts started.
