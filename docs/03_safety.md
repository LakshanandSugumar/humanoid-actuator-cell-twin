# 3. Safety concept

Illustrative only: a real cell needs a risk assessment to ISO 12100, a
certified safety PLC or relay, and validation to ISO 13849-2. The point here
is to design the safety functions and test their logic before hardware exists.

## Hazards and measures

| Hazard | Where | Measure | Safety function |
| --- | --- | --- | --- |
| Robot collision / crushing | operator side (open front) | laser scanner, collaborative SSM | SF4, SF6 |
| Robot, dial, press, nutrunner | rear maintenance access | interlocked doors | SF2 |
| Drawer crushing, robot in tray zone | tray loading opening | type 4 light curtain | SF3 |
| Any | panel and rework bench | 2 E-stops | SF1 |
| Welded power contactor | power circuit | EDM of K1/K2 | SF5 |
| Robot ignores a speed / stop request | robot controller | plausibility check | SF6 |

## Safety functions

| SF | Input | Reaction | Reset | Target PL (illustrative) |
| --- | --- | --- | --- | --- |
| SF1 | E-stop ES1/ES2, 2 NC channels, 200 ms discrepancy | stop cat. 1, K1/K2 off | manual | PL d, cat. 3 |
| SF2 | Door DR1/DR2, 2 channels | stop cat. 1, K1/K2 off | manual | PL d, cat. 3 |
| SF3 | Light curtain, 2 OSSD (100 ms discrepancy) | drawer STO always; cell trips only if the robot is in the tray zone or the drawer moves | manual (if tripped) | PL d, cat. 3 |
| SF4 | Scanner warning field | safely limited speed 250 mm/s | automatic | PL d |
| SF4 | Scanner protective field | protective stop SS2, restart 1 s after clear | automatic | PL d |
| SF5 | K1/K2 feedback | no restart, latched fault 10 | manual | PL d |
| SF6 | Robot SLS / standstill feedback | SLS not confirmed in 500 ms or no standstill 1 s after SS2: escalate to cat. 1 | manual | PL d |

## Speed and separation (SF4)

The protective field size follows the separation formula of ISO/TS 15066
(after ISO 13855), with illustrative values: person speed 1.6 m/s, scanner
response 0.1 s, robot reaction 0.05 s, stopping time 0.25 s per m/s of robot
speed, intrusion distance and uncertainty 0.2 m:

```
S_p = 1.6 (0.10 + 0.05 + 0.25 v) + 0.10 v + 0.20
```

At full speed (1.5 m/s) that is 1.19 m; at SLS 250 mm/s it is 0.56 m. The
scanner switches its field set with the robot's speed, which the HMI draws
live around the robot.

## How it is checked

`python/tests/test_safety.py` drives the program through the plant model and
checks each function: stop reaction, which outputs drop, that a reset is
needed (or not, for SF4), discrepancy latching, the welded contactor, and a
robot that ignores SLS. See [04_commissioning.md](04_commissioning.md).
