# 4. Commissioning test sheet

Every line of a typical site acceptance sheet maps to an automated test that
runs the real ST program against the plant model. `cd python && pytest`
runs all 57 tests in about 6 minutes on one core.

| # | Check | Test |
| --- | --- | --- |
| **I/O** | | |
| 1 | I/O list, generated code and CSV agree | `test_io.py::test_generated_files_are_up_to_date` |
| 2 | Names and addresses unique | `test_io.py::test_names_unique_and_addresses_unique` |
| 3 | Plant drives every input, program writes every output | `test_io.py::test_plant_produces_exactly_the_inputs`, `test_every_output_is_written_by_the_program` |
| **Safety** | | |
| 4 | E-stop stops everything, reset needed | `test_safety.py::test_sf1_estop_stops_everything_and_needs_reset` |
| 5 | E-stop channel discrepancy latches | `test_safety.py::test_sf1_channel_discrepancy_latches` |
| 6 | Door interlock | `test_safety.py::test_sf2_door` |
| 7 | Light curtain trips only with a hazard behind it | `test_safety.py::test_sf3_curtain_trips_only_with_hazard` |
| 8 | Drawer stops on curtain | `test_safety.py::test_sf3_drawer_motion_stops_on_curtain` |
| 9 | Speed and separation: SLS, SS2, auto restart | `test_safety.py::test_sf4_speed_and_separation` |
| 10 | Welded contactor detected | `test_safety.py::test_sf5_welded_contactor` |
| 11 | Robot ignoring SLS escalates to stop | `test_safety.py::test_sf6_robot_ignores_sls` |
| 12 | Air loss aborts | `test_safety.py::test_air_loss_aborts` |
| **Process** | | |
| 13 | Nominal part passes every check | `test_process.py::test_nominal_part_passes_everything` |
| 14 | Vision measures bearing offset within ±0.02 mm | `test_process.py::test_vision_measures_bearing_offset` |
| 15 | Vision finds missing / inverted / offset seal | `test_process.py::test_vision_finds_seal_problems` |
| 16 | Press-fit force/depth windows | `test_process.py::test_press_fit_monitoring` |
| 17 | Spiral search and jam detection | `test_process.py::test_spiral_search_and_jam` |
| 18 | Screw defects (cross-thread, stripped, missing) | `test_process.py::test_screw_thread_defects` |
| 19 | EOL grading | `test_process.py::test_eol_grades` |
| **Sequence and modes** | | |
| 20 | Production cycle time and genealogy | `test_cell.py::test_normal_production_cycle_time_and_genealogy` |
| 21 | OEE = A × P × Q | `test_cell.py::test_oee_is_product_of_its_factors` |
| 22 | Cycle stop and restart | `test_cell.py::test_cycle_stop_finishes_the_dwell_then_restart` |
| 23 | Run-out empties the dial | `test_cell.py::test_run_out_empties_the_dial` |
| 24 | Reject, rework and re-entry with reduced route | `test_cell.py::test_reject_rework_and_reentry` |
| 25 | 3 consecutive NOK stops the cell | `test_cell.py::test_consecutive_nok_limit_stops_the_cell` |
| 26 | Tracking mismatch | `test_cell.py::test_tracking_mismatch_part_removed_by_hand` |
| 27 | Equipment faults and recovery (vacuum, dial pin, camera, nutrunner, EOL tester) | `test_cell.py::test_equipment_fault_and_recovery` |
| 28 | Robot drops a part | `test_cell.py::test_robot_drops_part` |
| 29 | MES offline: no record, no release | `test_cell.py::test_mes_offline_no_record_no_release` |
| 30 | Tray exchange with the operator | `test_cell.py::test_tray_exchange_with_operator` |
| 31 | Mode change refused while running | `test_cell.py::test_mode_change_refused_while_running` |
| 32 | Manual jog interlocks | `test_cell.py::test_manual_jog_interlocks` |
| **Communication** | | |
| 33 | OPC UA read / write round trip, write protection | `test_opcua.py::test_opcua_read_write_roundtrip` |
| **Runtime** | | |
| 34 | ST compiler: timers, integer maths, CASE, FBs, errors | `test_stplc.py` |
| **Fault recovery** (found by the campaign in [06](06_fault_recovery.md)) | |
| 35 | E-stop while the dial is between detents (3 positions): tracking kept | `test_safety.py::test_estop_during_dial_index_keeps_tracking` |
| 36 | Robot loses the last housing of a tray: tray exchange still happens | `test_cell.py::test_robot_drops_the_last_housing_of_a_tray` |
| 37 | EOL tester drops out in mid-test: one reset is enough | `test_cell.py::test_eol_tester_dropout_during_a_test_needs_one_reset` |
