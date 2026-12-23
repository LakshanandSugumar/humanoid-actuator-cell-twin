# 6. Fault recovery and MTTR

Every fault the test bench can inject, injected at a random point of the 18 s
cycle into a cell that is producing, then recovered the way an operator would:
safety reset if the safety circuit tripped, HMI reset, Start. The campaign
measures the part of the downtime the machine is responsible for, and checks
that no fault corrupts the part data.

```bash
cd python
python -m tools.recovery_campaign --seeds 1 2 3 4 5 6 --jobs 3   # ~15 min, docs/results/recovery_campaign.json
python -m tools.recovery_campaign --table                         # the table below from that file
```

## Conditions

- One continuous production run per seed: 180 s warm-up, then the 17 faults
  in a random order, 150 s of production between faults. 6 seeds, 102
  fault injections in all.
- Injected process defects off (natural part variation stays on, so the odd
  press-fit force reject still happens), so the parts counted NOK are the
  ones the fault caused.
- The operator follows one procedure for every fault and tries it a second
  time if the cell does not produce a part within 120 s.
- Detection: time from the fault to the cell reacting: ABORTED or STOPPED, a
  new alarm, or SUSPENDED (starved or blocked) for a material shortage or a
  stopped downstream line. Information messages of normal operation
  (person in the warning field, drawer held by the curtain while a tray is
  changed, starved, tray exchange) do not count, except where that message is
  the expected reaction.
- Restart: from Start to the next finished part.
- MTTR estimate: 60 s walk-up and diagnosis + the repair time assumed for the
  fault (in the JSON) + the measured restart. **Only the restart is
  measured**; the operator's share is an assumption, stated so it can be
  replaced with real data.

## Results

| Fault | Reacted | Detect median / max (s) | Alarm names the cause | Recovered (1st try) | Restart to next part median / max (s) | Parts NOK | MTTR estimate (s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| door_opened | 6/6 | 0.01 / 0.01 | 6/6 | 6/6 (6) | 16.4 / 19.35 | 0 | 106 |
| estop_pressed | 6/6 | 0.01 / 0.01 | 6/6 | 6/6 (6) | 10.4 / 18.91 | 0 | 100 |
| air_low | 6/6 | 0.01 / 0.01 | 6/6 | 6/6 (6) | 11.3 / 13.43 | 0 | 191 |
| hand_in_tray_opening | 5/6 | 0.01 / 0.01 | 5/5 | 6/6 (6) | 9.2 / 23.91 | 0 | 69 |
| mes_offline | 6/6 | 1.81 / 2.01 | 6/6 | 6/6 (6) | 9.3 / 18.25 | 0 | 189 |
| robot_drop | 6/6 | 3.45 / 8.02 | 6/6 | 6/6 (6) | 12.8 / 21.94 | 0 | 133 |
| unload_z_stuck | 6/6 | 5.88 / 16.68 | 6/6 | 6/6 (6) | 3.6 / 3.63 | 0 | 364 |
| seal_feeder_empty | 6/6 | 7.06 / 11.12 | n/a | 6/6 (6) | 9.6 / 9.8 | 0 | 130 |
| vacuum_leak | 6/6 | 9.2 / 25.33 | 6/6 | 6/6 (6) | 21.1 / 33.53 | 0 | 261 |
| camera_offline | 6/6 | 9.49 / 27.69 | 6/6 | 6/6 (6) | 19.5 / 28.53 | 0 | 200 |
| dial_pin_stuck | 6/6 | 11.14 / 18.07 | 6/6 | 6/6 (6) | 5.2 / 5.16 | 0 | 365 |
| nutrunner_offline | 6/6 | 12.65 / 20.84 | 6/6 | 6/6 (6) | 14.8 / 14.8 | 0 | 195 |
| cover_lift_stuck | 6/6 | 13.27 / 17.24 | 6/6 | 6/6 (6) | 18.1 / 29.73 | 0 | 378 |
| cover_mag_empty | 6/6 | 14.55 / 15.42 | 6/6 | 6/6 (6) | 16.6 / 20.24 | 1 | 137 |
| eol_offline | 6/6 | 24.29 / 29.37 | 6/6 | 6/6 (6) | 20.9 / 25.95 | 1 | 201 |
| downstream_stopped | 6/6 | 117.38 / 148.29 | n/a | 6/6 (6) | 21.3 / 23.05 | 0 | 81 |
| dmc_noread | retried, no stop 6/6 | - | n/a | - | - | 0 | 0 |

Detection and restart in seconds of cell time; "Alarm names the cause" counts
trials where the first-out fault or an active alarm is the expected code
(n/a: the right reaction is SUSPENDED with an information message, no fault).
Parts NOK: parts sent to reject or rework in the 150 s after the fault; with
injected defects off, the two here are either the fault's part or the rare
natural press-fit reject.

| Over all 6 runs (`integrity` in the JSON) | Result |
| --- | --- |
| Fault injections recovered with the standard procedure | 102 of 102, all on the first attempt |
| Unload records in the MES = PLC part count | equal in every run (157-169 parts per run) |
| Serial shipped good twice | none |
| Part shipped good with a failed operation not covered by a successful rework | none |

Reading the table:

- **Safety stops** (door, E-stop, air, hand in the tray opening) react in one
  10 ms scan. A hand in the tray opening only stops the cell when there is a
  hazard behind it (robot in the tray zone or drawer moving); otherwise the
  drawer is held (information 16), which is the intended reaction. In one
  trial the drawer was already held for a tray exchange when the hand came,
  so no new reaction could be measured.
- **Device timeouts** (vacuum, camera, nutrunner, cover lift, dial pin, unload
  lift, EOL tester) are found by step supervision: 6-25 s, the step's own time
  plus its timeout. Shorter timeouts would find them sooner at the cost of
  false alarms on slow but good cycles.
- **A stopped downstream line** is absorbed by the outfeed buffer for about
  2 minutes before the cell reports blocked; **an empty seal feeder** makes the
  cell report starved within about 7 s; neither is a fault.
- **A single DMC no-read** is absorbed by the automatic second read: no stop,
  6 of 6.
- **MTTR** is dominated by the assumed repair times; the machine's share
  (restart to the next good part) is 4-21 s median. The longest restarts are
  where the fault left a part half processed and the station repeats its step.

## What the campaign found

The first runs stopped short; each cause was a PLC bug, fixed in `plc/st` with
a test that fails on the program before the fix (bugs J-L in
[05_results.md](05_results.md)):

| Found as | Cause | Fix | Test |
| --- | --- | --- | --- |
| Run 2 stuck in fault 205 "part on a nest that should be empty" after an E-stop | E-stop while the dial was between detents: the index output stayed on, so when power came back the dial finished its move while the PLC sequence was frozen, and the index was never counted | Index drive commanded only while the sequence runs; after the restart the PLC drives to the next detent and counts the index then | `test_safety.py::test_estop_during_dial_index_keeps_tracking` (3 positions) |
| Run 6 starved for the rest of the run after the robot dropped a part | The robot lost the last housing of a tray; with no job it stayed parked above the tray, and the drawer may not move while the robot is in the tray zone | With no job, the robot goes home unless it is clear of both the dial and the tray zone | `test_cell.py::test_robot_drops_the_last_housing_of_a_tray` |
| 2 of 6 EOL tester dropouts needed a second reset | Back online, the tester first finishes the test it was running (12 s); the PLC faulted "not ready" after 5 s | Wait up to 15 s, longer than one test | `test_cell.py::test_eol_tester_dropout_during_a_test_needs_one_reset` |

The plant model was also corrected: a dial move cut off by a stop now stays
where it stopped until the drive is commanded again (before, power coming back
finished the move by itself).

## Limits

- The faults are the ones the bench can inject, one at a time; combined faults
  and faults during recovery are not covered.
- The operator's walk-up, diagnosis and repair times are assumptions, not
  measurements. Replace them with maintenance records to get a real MTTR.
- Detection depends on where in the cycle the fault lands; 6 runs give the
  median and the spread, not a distribution tail.
