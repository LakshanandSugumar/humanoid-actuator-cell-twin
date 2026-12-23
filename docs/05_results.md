# 5. Results

## Production run on the twin

40 simulated minutes of auto production with the default defect rates
(about 10 % of parts get one injected process defect) and the operator agent
loading trays and reworking rejects:

| KPI | Value |
| --- | --- |
| Ideal cycle | 18.0 s (robot-bound) |
| Average cycle | 18.9–19.1 s |
| Output | ~190 parts/h |
| Availability | 0.966 |
| Performance | 0.906 |
| OEE | ~0.79 |
| First-pass yield | ~0.90 (set by the injected defect rate) |

The station busy bars on the HMI show the robot (P1 + P2, ~17 s of 18 s) as
the bottleneck; P4 (11.4 s) and P5 (13.4 s) have slack. The next cycle-time
step would be a second gripper or moving the seal press-fit to P3.

## Bugs caught in simulation

These were found by running the program against the twin, before any
hardware. Each would have cost time on site.

| # | Bug | How it showed up | Fix |
| --- | --- | --- | --- |
| A | Tracking arrays indexed with 0 on the first scan | runtime stopped the PLC at power-up (array bounds) | initialise indexes to 1 |
| B | Fault reset needed two presses | a station fault was re-evaluated in the same scan, before the stations cleared it | hold the reset for 300 ms |
| C | Screw NOK codes 401–406 collided with cover/screw alarm codes 401–406 | HMI showed "cover magazine empty" for a cross-threaded screw | screw results moved to 71–76 |
| D | Cell stalled in EXECUTE after 40 parts | cover magazine ran empty, no alarm, no state change; performance fell from 0.90 to 0.48 | magazine-empty wait counts as starved, operator refill task, alarm 401 |
| E | Alarm flood | info alarms ("person in warning field") latched until acknowledged | alarm classes; info alarms clear themselves |
| F | Vision under-reported bearing offsets by ~30 % | parts at 0.12 mm measured 0.085 mm and passed (escapes) | wider edge search window, corrected bore radius; now ±0.015 mm |
| G | Cycle time 28 s instead of 18 s | busy bars showed the robot at 26 s per dwell | joint speed limits and approach moves re-tuned |
| H | OEE performance read low after a start | the dial fill (5 cycles with no output) was counted | counters reset after the dial is full |
| I | Missing seal not detected | seal-missing threshold tuned on the wrong grey level | threshold from measured image statistics |
| J | E-stop in the middle of a dial index broke part tracking | found by the fault-recovery campaign ([06](06_fault_recovery.md)): the index output stayed on through the stop, so when power came back the dial finished its move while the PLC sequence was frozen; the index was never counted and every restart ended in fault 205 "part on a nest that should be empty" | the index drive is only commanded while the sequence runs; on restart the PLC drives the dial to the next detent and counts the index then (`test_estop_during_dial_index_keeps_tracking`, 3 positions) |
| K | Cell starved for good after the robot lost the last housing of a tray | found by the fault-recovery campaign (seed 6): after the reset the robot had no job and stayed parked above the tray, and the drawer may not move while the robot is in the tray zone, so the tray exchange never started | with no job, the robot goes home unless it is clear of both the dial and the tray zone (`test_robot_drops_the_last_housing_of_a_tray`) |
| L | EOL tester dropout in mid-test needed two resets | found by the fault-recovery campaign (2 of 6 dropouts): back online, the tester first finishes the test it was running (12 s), and the PLC faulted 504 "not ready" after 5 s | the PLC waits up to 15 s, longer than one test, for the tester to be ready (`test_eol_tester_dropout_during_a_test_needs_one_reset`) |

## Estimated time saved

An estimate, not a measurement. Assumptions: a typical on-site debug costs
2–6 hours per logic bug like A–E and G–H (find, fix, re-test with the line
waiting) and a day for a measurement bug like F or I (gauge parts, re-teach);
manual safety validation of SF1–SF6 is about a day of witnessed tests, which
the test suite does not replace but shortens to one confirming pass.

| Item | On site (estimate) | In simulation |
| --- | --- | --- |
| Logic bugs A–E, G, H, J–L | ~25 h | found and fixed in the twin |
| Measurement bugs F, I | ~12 h | found and fixed in the twin |
| Safety function tests | ~8 h first pass | ~5 min per run of `test_safety.py`, repeatable |
| **Total** | **~45 h of line time** | **~1.5 h of test runs** |

The bigger saving is risk: an escape like F ships bad joints until someone
notices, and a stall like D looks like an idle line rather than a fault.
