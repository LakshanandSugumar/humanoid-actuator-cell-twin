# 1. Cell design

A generic cell that assembles and tests rotary joint actuators for a humanoid
robot (brushless motor + 9:1 planetary stage in a housing with an output
bearing, a shaft seal and a cover held by six M4 screws). Equipment and
processes are generic and publicly described; all numbers are illustrative.

## Layout

A 6-position rotary dial (indexing table, lock pin, nest sensors) sits next to
a 6-axis industrial robot with a force/torque sensor and a pneumatic gripper.
The front of the cell is open for collaborative operation and watched by a
safety laser scanner; kitted trays come in on a drawer through a light
curtain; the rear has two interlocked maintenance doors.

```
              rear doors (interlocked)
   +-----------------------------------------------+
   | bearing   seal          P3 vision     covers  |
   | presenter presenter                   magazine|
   |                    P2 ------- P4 cover+screws |
   |      ROBOT            (dial)                  |
   |                    P1 ------- P5 EOL tester   |
   |   drawer + trays         P6 unload            |
   +---[ light curtain ]----------+ good outfeed ----->
          operator side           \ reject / rework lane
        (scanner: warning +            \  rework bench
         protective fields)
```

## Stations and operations

| Pos | Station | Operation (route bit) | Measured / checked |
| --- | --- | --- | --- |
| infeed | Drawer with kitted trays | 6 housings + 6 motor-gear units per tray, rework re-entry nest | part present, housing orientation (key flat) |
| P1 | Robot load + DMC reader | load housing (1), read serial, MES check-in | DMC decoded, MES route |
| P2 | Robot, F/T sensor | insert motor-gear unit (2) with spiral search; press-fit bearing (4) and seal (8) | contact force, search turns; force-displacement window |
| P3 | Camera | vision check (16) | bearing offset (mm), seal present / inverted / offset |
| P4 | Cover placer + screwdriving system | cover pick-and-place (vacuum), 6 screws in star order (32) | torque, angle from snug, rundown angle per screw |
| P5 | EOL test bench | motion profile (64) | no-load current, torque ripple, backlash, winding temperature rise, phase imbalance, Kt |
| P6 | Unload + diverter | good outfeed or reject/rework lane | part seen in chute, final MES record |

A part that is NOK at any operation gets no further operations (its route is
cut) and is unloaded to the reject lane. The operator reworks it at the bench;
the MES gives it a reduced route when it re-enters (see
[02_plc_program.md](02_plc_program.md#mes-handshake-and-traceability)).

## Cycle time budget (ideal 18 s)

The robot serves P1 and P2 and is the bottleneck by design:

| Robot job | Time |
| --- | --- |
| load housing from tray to P1 | 2.7–3.1 s |
| insert motor-gear unit (incl. 0–2 s spiral search) | 4.5–5.5 s |
| press-fit bearing | 4.7 s |
| press-fit seal | 3.7 s |
| return clear of the dial | 0.6 s |
| **robot total** | **~17 s** |
| dial index (unlock, 60°, lock) | ~1.6 s |

Other stations in one dwell: P3 0.8 s, P4 11.4 s, P5 13.4 s, P6 2.1 s.
Measured on the twin: 18.9 s average cycle, about 190 parts per hour.

## Generic actuator data used by the models

| Item | Value |
| --- | --- |
| motor torque constant | 0.105 Nm/A (motor side) |
| gear ratio | 9:1, efficiency 0.92 |
| rated output torque | 18 Nm |
| bearing press force window | 600–1500 N, depth 5.95–6.05 mm |
| seal press force window | 80–300 N, depth 2.90–3.10 mm |
| screw | M4, stop at 2.2 Nm, window 2.0–2.4 Nm and 20–75° from 0.6 Nm snug |
| EOL limits | no-load current ≤ 1.2 A, ripple ≤ 6 %, backlash ≤ 12 arcmin, ΔT ≤ 6 °C, imbalance ≤ 5 % |
| vision limits | bearing offset ≤ 0.10 mm, seal offset ≤ 0.15 mm |
