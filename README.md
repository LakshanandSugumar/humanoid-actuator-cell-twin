# Humanoid actuator cell twin

Virtual commissioning of a generic cell that assembles and tests rotary joint
actuators for a humanoid robot. The PLC program (IEC 61131-3 Structured Text)
runs in lockstep with a plant simulation, publishes its tags over OPC UA, and
is operated from a web HMI. Faults are injected from a test bench panel; 57
automated commissioning tests check the safety functions, sequences, process
checks and traceability before any hardware exists.

![demo](media/demo.gif)

**Demo video (3 min):** [media/demo.mp4](media/demo.mp4): a production cycle,
a person walking up to the robot (speed and separation monitoring), an
injected cover-vacuum fault and its recovery, a NOK part through the reject
and rework lane, a traceability lookup and an E-stop.

Equipment and processes are generic and publicly described; all numbers are
illustrative.

## Architecture

![architecture](docs/architecture.svg)

| Layer | What it is |
| --- | --- |
| Soft PLC | `plc/st/*.st` compiled and scanned every 10 ms by `python/stplc` |
| Plant model | `python/plant`: 6-axis robot (DH kinematics, IK, SLS and stop ramps), rotary dial, drawer and kitted trays, press-fit force-displacement curves, spiral-search insertion, synthetic camera image + measurement, torque-angle screwdriving, EOL motor test (ripple, backlash, temperature, current), operator agent, fault injection |
| MES | `python/mes`: SQLite traceability (serial, station results, curves, timestamps), route and rework decisions |
| OPC UA | `python/cell/runner.py`: asyncua server exposing 247 PLC tags; HMI writes go through a method that only accepts `HMI_*` tags |
| HMI | `python/hmi`: web HMI as an OPC UA client: modes, alarms (first-out), cycle time, FPY, OEE, station busy bars, process charts, per-serial traceability |

## The cell

Rotary 6-position dial served by one robot with a force/torque sensor:

| Pos | Station |
| --- | --- |
| infeed | drawer with kitted trays (part present + orientation), rework re-entry nest |
| P1 | robot loads the housing, DMC read, MES check-in |
| P2 | robot inserts the motor-gear unit, press-fits bearing and seal (force-guided) |
| P3 | vision: bearing offset, seal present / inverted / offset |
| P4 | cover placer + 6 screws, torque/angle per screw |
| P5 | end-of-line motor test |
| P6 | unload to good outfeed or reject / rework lane |

Safety: 2 E-stops and 2 interlocked doors (dual channel, restart interlock),
a light curtain at the tray opening that trips only with a hazard behind it,
a laser scanner for collaborative speed and separation monitoring (SLS and
SS2 with automatic restart), contactor monitoring, and a plausibility check
that the robot actually slows down and stops.

## Results

| | |
| --- | --- |
| Cycle time | 18.9–19.1 s average (18 s ideal, robot-bound), ~190 parts/h |
| OEE / FPY (40 min run with injected defects) | ~0.79 / ~0.90 |
| Bugs caught in simulation | 12 (stall after 40 parts, vision escapes, code collisions, double reset, E-stop in mid-index, ...) |
| Fault recovery: 17 faults x 6 runs injected at random points of the cycle | 102 of 102 recovered on the first attempt with the standard procedure, part data intact; 3 PLC bugs found and fixed ([06](docs/06_fault_recovery.md)) |
| Estimated line time saved | ~45 h of on-site debugging vs ~1.5 h of test runs |

Details and assumptions: [docs/05_results.md](docs/05_results.md).

## Run it

Python 3.11+:

```bash
cd python
pip install -r requirements.txt
python -m cell.runner --fresh-db --warmup 120   # PLC + plant + MES + OPC UA on opc.tcp://127.0.0.1:4840/cell/
python -m hmi.server                            # HMI on http://127.0.0.1:8080
pytest                                          # 57 commissioning tests, ~6 min
python -m tools.recovery_campaign --seeds 1 2 3 4 5 6 --jobs 3   # fault-recovery campaign, ~15 min
```

Re-generate the I/O code after editing `python/plant/io_map.py`:
`python -m tools.gen_io`. Re-record the demo (needs Node + Playwright):
`node tools/record_demo.js /tmp/demo`.

## Docs

1. [Cell design](docs/01_cell_design.md): layout, stations, cycle time budget, actuator data
2. [PLC program](docs/02_plc_program.md): states, tracking, MES handshake, alarms, OEE
3. [Safety concept](docs/03_safety.md): hazards, safety functions, separation distance
4. [Commissioning sheet](docs/04_commissioning.md): each check mapped to a test
5. [Results](docs/05_results.md): KPIs, bugs caught, time saved
6. [Fault recovery and MTTR](docs/06_fault_recovery.md): every injectable fault, detection, restart, traceability
7. [I/O list](docs/io_list.csv)

## Related

The ST compiler and the safety function blocks come from my earlier
production cell project; the vision approach follows my vision inspection
station.
