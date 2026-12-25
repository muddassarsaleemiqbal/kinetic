# Every estimate in the engine

Written by `tools/plan/estimates.py` from the source's own words, not by hand: a constant is here because its doc comment calls it
an estimate, and leaves this list when it gets a source. For the quality gate's row R9 (`docs/roadmap/phase-1-gate.md`; decision §1449).

687 constants and 196 more numbers inside functions and structures, in 56 crates. An estimate is a number no source we could read gives for the
thing itself: a typical value from experience of like parts, or one fitted to how a thing is known to behave. Labs and stress scenes are left out,
since their numbers are choices of a scene.


## The tests that hinge on an estimate

368 of the constants were each made a quarter more, then a fifth less, and their crate's tests run (`docs/research/estimates-moved.json`). These 183 tests failed
with one of them moved: what they show is as good as the estimate, and no better. Every other test of those crates stands whichever way one is moved.

| Crate | Test | Estimates it hinges on |
|---|---|---|
| kn-couple-air-water | `cables::tests::a_run_stretches_slackens_in_the_cold_and_parts` | `EIGHTH` |
| kn-couple-air-water | `governor::tests::oil_moves_the_blades_as_the_valve_lets_it` | `BAND`, `LIGHT` |
| kn-couple-air-water | `governor::tests::without_oil_it_runs_fine_or_feathers` | `LIGHT` |
| kn-couple-air-water | `swash::tests::a_hard_pull_at_speed_takes_the_collective_back` | `PITCH_RATE` |
| kn-couple-air-water | `swash::tests::the_hand_holds_what_the_boost_does_not` | `PITCH_RATE` |
| kn-couple-damage | `tests::nuts::a_loose_truck_wheel_breaks_its_studs_one_after_another` | `SPREAD` |
| kn-couple-impact | `intrusion::tests::a_hose_is_pinched_and_then_cut` | `NARROWS` |
| kn-couple-machines | `air_cooled::tests::a_flywheel_fan_carries_a_singles_heat_away` | `STILL` |
| kn-couple-machines | `air_cooled::tests::what_stops_its_air_heats_it` | `STILL` |
| kn-couple-machines | `cooling::tests::a_low_hole_drains_by_itself_to_its_own_height` | `HEIGHT` |
| kn-couple-machines | `fuel::tests::a_blocked_cap_starves_the_engine` | `IN` |
| kn-couple-machines | `fuel::tests::a_dry_tank_leaves_air_that_has_to_be_bled` | `FILLS`, `LOCKED` |
| kn-couple-machines | `fuel::tests::a_start_waits_for_the_rail_and_wax_shuts_the_filter` | `WAX` |
| kn-couple-machines | `fuel::tests::port_injectors_live_on_the_pump` | `SETTING` |
| kn-couple-machines | `fuel::tests::water_fills_the_bowl_and_then_goes_through` | `BOWL` |
| kn-couple-machines | `fuel_heater::tests::short_runs_choke_it_and_a_long_one_cleans_it` | `HOLDS` |
| kn-couple-machines | `mirror::tests::it_blurs_at_one_speed` | `CLAMPS` |
| kn-couple-machines | `mirror::tests::its_arm_is_a_cantilever` | `CLAMPS` |
| kn-couple-machines | `ups::tests::a_rack_rides_a_failure_on_its_battery` | `RACK` |
| kn-couple-machines | `ups::tests::an_overload_stops_it` | `RACK` |
| kn-couple-machines | `ups::tests::it_follows_its_mains` | `RACK` |
| kn-couple-machines | `weigher::tests::a_machine_that_rocks_weighs_by_how_heavy_things_are` | `COVERS` |
| kn-couple-machines | `weigher::tests::a_steady_lift_weighs_the_load_in_the_bucket` | `COVERS` |
| kn-couple-machines | `weigher::tests::a_weighing_each_way_cancels_what_the_pins_take` | `COVERS` |
| kn-couple-rigging | `cable::tests::a_parted_rope_whips_back` | `WEAKENS` |
| kn-couple-rigging | `gear::tests::gear_loses_by_how_it_is_used` | `PROOFED`, `LATCH` |
| kn-couple-sensors | `tests::a_receiver_is_as_good_as_its_class_and_lost_under_a_roof` | `SETTLES` |
| kn-couple-terrain | `leg::tests::a_leg_goes_over_a_stone_at_its_release_and_sets_itself_again` | `RUBS` |
| kn-couple-terrain | `tine::tests::a_plough_that_does_not_scour_pushes_its_slice_along` | `BUILDS` |
| kn-couple-terrain | `tine::tests::a_rusty_board_scours_when_the_slice_has_rubbed_it_bright` | `BUILDS`, `RUBS_OFF` |
| kn-couple-traction | `rail_rows::tests::points::a_point_machine_throws_its_switch_and_proves_it` | `LEAD` |
| kn-couple-weather | `bonnet::tests::snow_and_wind_count` | `ARM` |
| kn-couple-weather | `drift::tests::a_slanting_wind_fills_it_too` | `DRIFTED` |
| kn-couple-weather | `fabric::tests::a_strip_bellies_as_a_membrane_does` | `LORRY` |
| kn-couple-weather | `front::tests::snow_dims_a_diode_lamp_and_not_a_filament` | `FILAMENT` |
| kn-couple-weather | `heated::tests::a_crack_leaves_a_white_strip` | `BEADS` |
| kn-couple-weather | `heated::tests::it_clears_the_nights_frost_in_minutes` | `BEADS` |
| kn-couple-weather | `lens::tests::a_filament_keeps_its_lens_warm_and_a_diode_does_not` | `FILAMENT` |
| kn-couple-weather | `lens::tests::snow_and_glaze_cover_a_cold_lens` | `FILAMENT`, `STILL` |
| kn-couple-weather | `tarp::tests::a_loose_side_beats` | `LORRY` |
| kn-couple-weather | `tarp::tests::an_old_sheet_goes_at_thirty` | `LORRY` |
| kn-couple-weather | `window::tests::it_shuts_stalls_and_stays` | `BEARS` |
| kn-crop | `bale::tests::a_bale_springs_out_until_its_net_holds_it_and_rolls_on_a_hill` | `KNITTED`, `RELAXES` |
| kn-crop | `chamber::tests::a_bale_takes_a_tenth_of_its_last_power_at_half_its_mass_and_the_measured_mean` | `FEEDS`, `HAY` |
| kn-drivetrain | `belt::tests::a_slack_belt_burns_itself_out_and_a_wet_one_dries` | `GRIPS` |
| kn-drivetrain | `belt::tests::it_slips_where_euler_and_eytelwein_say` | `GRIPS` |
| kn-drivetrain | `cable::tests::ice_locks_it_and_a_frayed_one_parts` | `ICE`, `BRAKE` |
| kn-drivetrain | `cable::tests::it_passes_what_its_bends_leave` | `RUBS`, `BRAKE` |
| kn-drivetrain | `chain::tests::it_lasts_what_it_is_rated_for` | `WEARS` |
| kn-drivetrain | `clutch::servo::tests::air_takes_most_of_the_spring` | `TRUCK` |
| kn-drivetrain | `clutch::wet::tests::an_open_pack_flings_its_oil_out` | `FED` |
| kn-drivetrain | `leg::tests::it_goes_into_gear_at_an_idle_and_grinds_at_speed` | `CHIPS` |
| kn-drivetrain | `variator::tests::it_shifts_by_speed_and_backs_off_under_load` | `GRIPS` |
| kn-drivetrain | `variator::tests::it_slips_with_a_tired_spring_or_wet` | `GRIPS` |
| kn-drivetrain | `variator::tests::its_shoes_take_hold_with_speed` | `SCOOTER`, `SCOOTER` |
| kn-engine | `air::runners::tests::a_pipe_is_tuned_to_engelmans_speed` | `PIPE` |
| kn-engine | `engine::blown::a_supercharger_does_not_lag` | `CP_EXHAUST` |
| kn-engine | `engine::breath::tests::a_moving_cam_fills_the_torque_curve_at_both_ends` | `FLOAT` |
| kn-engine | `engine::c9::eng_01_its_fuel_goes_where_a_real_engines_goes` | `RIM`, `REFERENCE_BORE`, `CP_EXHAUST` |
| kn-engine | `engine::faults::a_clogged_filter_a_starved_rail_and_oil_in_the_air` | `DUCT`, `CP_EXHAUST` |
| kn-engine | `engine::faults::heavy_knock_breaks_the_ring_lands` | `BROKEN` |
| kn-engine | `engine::faults::lost_compression_costs_torque_and_the_gas_goes_where_the_hole_leads` | `CP_EXHAUST` |
| kn-engine | `engine::faults::over_revved_valves_float_and_then_bend` | `FLOAT`, `MEET` |
| kn-engine | `engine::fitted::a_dead_plug_kills_the_catalyst` | `CP_EXHAUST` |
| kn-engine | `engine::fitted::each_fuel_gives_its_own_power` | `PORTS` |
| kn-engine | `engine::fitted::recirculated_exhaust_saves_nox_until_its_valve_soots_up` | `CP_EXHAUST` |
| kn-engine | `engine::fitted::recirculation_does_not_stall_a_load` | `CP_EXHAUST` |
| kn-engine | `engine::genset::mech_06_the_genset_takes_its_block_loads_inside_iso_8528_5` | `RIM`, `CP_EXHAUST` |
| kn-engine | `engine::genset::mech_06_the_wastegate_holds_its_limit_at_rated_without_a_cycle` | `RIM`, `CP_EXHAUST` |
| kn-engine | `engine::knock::eng_03_eighty_seven_ron_knocks_six_degrees_earlier_than_ninety_eight` | `CP_EXHAUST` |
| kn-engine | `engine::knock::eng_03_the_ecu_retards_knock_away` | `CP_EXHAUST` |
| kn-engine | `engine::lit::a_plug_fouls_at_idle_and_cleans_itself_at_work` | `NOSE` |
| kn-engine | `engine::lit::a_spark_jumps_when_there_is_more_than_it_needs` | `DAMP` |
| kn-engine | `engine::scaling::eng_01_efficiency_rises_with_bore_from_a_garden_single_to_a_genset_v12` | `REFERENCE_BORE`, `CP_EXHAUST` |
| kn-engine | `engine::scaling::thin_hot_and_damp_air_takes_power_as_iso_1585_has_it` | `REFERENCE_BORE` |
| kn-engine | `engine::slowed::each_brake_holds_back_by_the_work_it_throws_away` | `CP_EXHAUST` |
| kn-engine | `engine::wet::water_met_at_speed_bends_the_rod` | `BUILT`, `SPRINGS` |
| kn-engine | `engine::wet::worn_stem_seals_smoke_on_the_overrun` | `GUIDES` |
| kn-engine | `exhaust::mouth::tests::a_rain_cap_stands_in_the_jet_and_chatters_at_idle` | `NARROWS`, `BOUNCE`, `CP_EXHAUST` |
| kn-engine | `exhaust::mouth::tests::an_engine_puffs_at_idle_and_blows_at_full_load` | `CP_EXHAUST` |
| kn-engine | `exhaust::runner::tests::a_cold_pipe_holds_the_heat_back_for_a_minute` | `CP_EXHAUST` |
| kn-engine | `exhaust::runner::tests::a_petrol_manifold_at_full_load_glows_and_its_books_balance` | `CP_EXHAUST` |
| kn-engine | `exhaust::tests::a_full_filter_is_burnt_clean_by_an_engine_that_works` | `CP_EXHAUST` |
| kn-engine | `exhaust::tests::eng_04_a_full_load_step_spools_smokes_and_the_filter_catches_it` | `CP_EXHAUST` |
| kn-engine | `turboshaft::tests::a_weak_start_burns_it` | `CP_EXHAUST`, `COLD`, `PARTS`, `INERTIA` |
| kn-engine | `turboshaft::tests::fuel_ahead_of_its_speed_surges_it` | `CP_EXHAUST`, `PARTS` |
| kn-engine | `turboshaft::tests::hot_and_high_it_has_little_left` | `CP_EXHAUST`, `PARTS` |
| kn-engine | `turboshaft::tests::it_gives_what_it_is_rated_at` | `CP_EXHAUST`, `PARTS` |
| kn-engine | `turboshaft::tests::too_little_fuel_puts_it_out` | `PARTS` |
| kn-fire | `cells::tests::a_cell_burns_as_larssons_did` | `GLOWS` |
| kn-fire | `cells::tests::a_smothered_cell_vents_all_the_same` | `GAS` |
| kn-fire | `crown::tests::a_low_dry_crown_lights_first` | `PACKED` |
| kn-fire | `crown::tests::brands_carry_it_on` | `BARK` |
| kn-fire | `extinguisher::tests::a_bottle_of_powder_lasts_a_quarter_of_a_minute` | `LEAKS` |
| kn-fire | `solid::tests::a_tyre_burns_out` | `RUBBER` |
| kn-fire | `solid::tests::it_cools_and_lights_again` | `AIR`, `RUBBER` |
| kn-fire | `solid::tests::rubber_lights_as_a_thick_solid` | `AIR`, `RUBBER` |
| kn-fire | `spill::tests::a_litre_runs_out_thin_or_stands_in_a_sump` | `EDGE` |
| kn-flood | `air::tests::shut_in_air_holds_the_sea_out_until_a_hatch_opens` | `HOLDS` |
| kn-hydro | `gland::tests::it_drips_as_it_should` | `GAP` |
| kn-impact | `breaking::tests::a_point_goes_as_deep_as_its_work_takes_it` | `TAKEN` |
| kn-impact | `glazing::tests::plastic_panes_bow_and_crack_where_glass_is_gone` | `CANOPY` |
| kn-impact | `handle::tests::a_handle_holds_past_thirty_g_and_takes_a_hand_to_pull` | `CAR` |
| kn-net-ac | `current_transformer::tests::its_open_ends_are_dangerous` | `DRAWS` |
| kn-net-ac | `magnetising::tests::it_is_quiet_at_rest_and_loud_when_switched_on` | `DISTRIBUTION` |
| kn-net-ac | `magnetising::tests::its_inrush_is_the_equations` | `DISTRIBUTION` |
| kn-net-ac | `tests::a_breaker_past_what_it_can_break_burns_out` | `ARC` |
| kn-net-dc | `tests::a_cars_fuse_burns_on_behind_four_hundred_volts` | `HOLDS` |
| kn-net-dc | `tests::insulated::it_carries_what_wire_tables_say` | `AIR` |
| kn-net-dc | `tests::insulated::the_wrong_fuse_lets_it_melt` | `FLOWS` |
| kn-net-dc | `tests::machines::an_alternators_brushes_wear_out_and_its_field_dies` | `BRUSHES` |
| kn-net-fluid | `tests::oil::a_joystick_moves_a_spool_by_its_pilot_pressure` | `MACHINE` |
| kn-net-fluid | `tests::oil::ends::its_oil_shuts_its_spool` | `SIZE_6` |
| kn-net-fluid | `tests::oil::steering::its_slopes_are_its_flows` | `DEAD` |
| kn-net-fluid | `tests::pistons::it_gives_and_takes_what_a_workshop_one_does` | `WARMS`, `INTO_HEAD`, `RUBS`, `BAKES` |
| kn-net-fluid | `tests::pistons::past_its_duty_its_valves_coke` | `BAKES` |
| kn-net-fluid | `tests::tools::a_breaker_strikes_at_its_makers_rate` | `PAVING` |
| kn-net-fluid | `tests::tools::a_screw_compressor_delivers_and_unloads` | `EXPONENT` |
| kn-person-balance | `fall::tests::settle_and_get_up` | `ON_ALL_FOURS` |
| kn-person-balance | `lipm::tests::per02d_feet_in_place_limit` | `TOE_REACH` |
| kn-person-balance | `lipm::tests::per02e_lean_and_release` | `TOE_REACH`, `REACTION`, `SWING`, `LONGEST_STEP` |
| kn-person-balance | `water::tests::per07b_sweep` | `BED_FRICTION` |
| kn-person-body | `skeleton::tests::wide_stance` | `HIP_SPAN` |
| kn-person-crowd | `vehicles::tests::one_caught_in_the_lane_leaves_it_the_short_way` | `ROOM` |
| kn-person-interact | `climb::tests::per12_three_points` | `MOVE`, `MARGIN`, `HANG` |
| kn-person-interact | `reach::tests::reaches_just_past_the_arm` | `INSIDE` |
| kn-person-interact | `reach::tests::reaches_leans_and_refuses` | `INSIDE` |
| kn-person-motion | `gait::tests::a_long_step_keeps_the_pace` | `SLOWEST` |
| kn-person-physio | `airway::tests::air_brings_them_round` | `FILLS` |
| kn-person-physio | `fatigue::tests::effects_and_heat` | `HEAT_FROM`, `REFERENCE` |
| kn-person-physio | `fatigue::tests::per_15_jog_and_sprint` | `REFERENCE` |
| kn-person-physio | `fatigue::tests::per_15_reserve_drain_and_recovery` | `REFERENCE` |
| kn-person-physio | `metabolic::tests::rest_and_work` | `ISOMETRIC_PER_NM` |
| kn-person-physio | `physio::tests::a_cold_carry_then_the_cab` | `REFERENCE` |
| kn-person-physio | `thermal::wet::tests::rain_soaks_faster_in_a_wind` | `HOLDS` |
| kn-rail | `hotbox::tests::the_bearing_at_east_palestine_reads_as_its_detectors_did` | `HOLDS`, `PASSES` |
| kn-rail | `pantograph::tests::it_meets_en_50318s_reference` | `REFERENCE` |
| kn-rail | `pantograph::tests::its_strips_wear_and_then_it_drops` | `REFERENCE` |
| kn-refrigeration | `circuit::tests::it_cools_and_dries_a_hot_day` | `PICKUP` |
| kn-refrigeration | `circuit::tests::it_fails_as_its_charge_leaks_away` | `PICKUP` |
| kn-refrigeration | `circuit::tests::its_switches_guard_it` | `PICKUP` |
| kn-storage | `lead_acid::abuse::tests::a_battery_left_flat_sulphates` | `HARDENS` |
| kn-storage | `lead_acid::abuse::tests::a_charge_tapers_to_the_gassing` | `R1_SHARE` |
| kn-storage | `lead_acid::abuse::tests::a_flat_battery_left_in_a_hard_frost_cracks` | `FREEZING` |
| kn-storage | `lead_acid::abuse::tests::an_overcharged_cell_boils_dry_and_is_topped_up` | `SPLIT`, `COVERS` |
| kn-storage | `lead_acid::tests::it_falls_to_its_cut_off_when_a_real_one_does` | `R1_SHARE` |
| kn-storage | `lead_acid::tests::st02_a_flat_battery_freezes_and_opens` | `FREEZING` |
| kn-storage | `lead_acid::tests::st02_cold_cranking_holds_its_rating` | `FREEZING` |
| kn-storage | `lithium::ageing::tests::measured_cells_fade_as_much` | `NMC` |
| kn-storage | `pack::tests::a_cold_fast_charge_ages_the_cells` | `NMC` |
| kn-storage | `pack::tests::a_dead_short_past_the_contactors_is_the_fuses` | `RATED` |
| kn-storage | `pack::tests::a_pack_closed_onto_an_empty_load_welds_its_contactors_one_by_one` | `NMC`, `PRECHARGE` |
| kn-storage | `pack::tests::a_pack_opens_as_its_insulation_goes` | `NMC` |
| kn-storage | `pack::tests::st03_a_weak_cell_sets_the_cut_off` | `NMC` |
| kn-storage | `pack::tests::st03_no_charge_below_freezing` | `NMC` |
| kn-structure | `fastening::tests::a_nut_is_turned_on_until_its_stud_draws` | `DRAWS` |
| kn-suspension | `axlebox::tests::a_full_wagon_meets_its_inner_springs` | `Y25` |
| kn-suspension | `axlebox::tests::past_its_play_the_horn_holds_it` | `Y25` |
| kn-suspension | `hands::tests::hands_wind_quickly_parked_and_steadily_at_speed` | `GRIP` |
| kn-suspension | `leaf::tests::a_stacks_rate_stress_and_loop` | `DRY` |
| kn-suspension | `spring::tests::a_coils_rate_and_its_binding` | `BOUND` |
| kn-suspension | `steel::tests::a_coil_sags_a_few_per_cent_in_ten_years` | `CREEPS` |
| kn-terrain-soil | `state::tests::clay_sticks_to_steel_as_its_water_has_it` | `STARTS` |
| kn-terrain-tool | `cutterbar::tests::it_cuts_and_takes_what_its_makers_say` | `THROWN` |
| kn-terrain-tool | `harrow::tests::it_takes_what_a_measured_one_takes` | `THREE_METRES` |
| kn-tree | `felling::tests::a_deep_notch_or_a_strap_keeps_it_whole` | `MIXED` |
| kn-tree | `felling::tests::a_tree_that_leans_back_needs_a_wedge` | `DRIVES` |
| kn-tree | `saw::tests::a_cut_takes_the_wood_s_energy` | `FORESTER` |
| kn-tyre | `gas::cut::tests::a_long_slit_runs` | `STRETCHED` |
| kn-tyre | `gas::cut::tests::a_split_rock_cuts_what_a_kerb_only_scuffs` | `HARD`, `SPLIT` |
| kn-tyre | `road::tests::mud_takes_over_a_third_of_a_new_tyres_grip_and_most_of_a_bald_ones` | `MUD` |
| kn-wear | `tests::a_soaked_pad_dries_out_within_five_stops` | `WET` |
| kn-wear | `tests::fluids::a_hose_that_rubs_wears_to_its_braid_and_then_bursts` | `RUBBED` |
| kn-wear | `tests::fuel_thins_oil_by_the_blending_index` | `LIGHT` |
| kn-weather-lightning | `craft::tests::a_square_foot_earths_a_boat_at_sea_and_not_on_a_lake` | `HULL` |
| kn-weather-lightning | `timber::tests::a_flash_that_goes_on_flowing_leaves_the_dried_wood_burning` | `IGNITES` |
| kn-weather-lightning | `timber::tests::a_weak_flash_only_scars_and_oak_holds_where_spruce_splits` | `WIDE`, `DRY` |
| kn-weather-lightning | `timber::tests::the_laboratory_board_pits_when_it_is_drier_and_splits_when_it_is_wetter` | `VENTS` |
| kn-weather-surface | `bearing::tests::it_sags_and_bends_as_a_plate_on_water` | `MODULUS` |
| kn-weather-surface | `creep::tests::golds_driving_load_keeps_its_freeboard_for_the_two_hours_allowed` | `MODULUS` |
| kn-weather-surface | `drift::tests::a_fence_traps_the_drift_the_highway_guide_measured` | `OPENEST` |
| kn-weather-surface | `drift::tests::a_full_drift_lets_the_rest_blow_on` | `OPENEST` |
| kn-weather-surface | `lying::tests::a_warm_roof_floats_it_in_eleven_minutes` | `FLOATS` |

## kn-aero-rotor


- `rotor/links.rs`: An estimate, since a blade's makers place its nose weight.

## kn-atmo

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `JET_LOST`, `wake/downwash.rs` | `[20.0, 40.0]` | Where the jet begins to be lost in the air about it and where nothing is left of it, in rotor radii from the wake's foot: estimates. | not moved yet |

## kn-body


- `film.rs`: A mineral's rough face is taken as a metal's, and greased rubber as greased metal: estimates, no source found. - **Iced**, the friction is what slides on ice, whatever is under it: steel 0.03, wood 0.05 and ice itself 0.1 at 0 °C (*Engineering ToolBox*), tyres 0.1 (*Container Handbook*, Table 1d); a mineral is taken as ice is, an estimate.

## kn-camera

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `SWAY`, `first_person/camera.rs` | `0.010` | The sideways sway's clamp, m; fore and aft is held to the same (estimate, `docs/decisions.md` §466). | none |
| `TILT_CORNER`, `first_person/camera.rs` | `0.3` | The high pass's corner on the head's tilt, Hz: slower tilt (a lean, a held head) is the gaze's to cancel (estimate, §466). | none |
| `FALL_FOLLOW`, `first_person/camera.rs` | `10.0` | The fall's follow: a critically damped spring of this natural frequency, rad/s (estimate, §466). | none |

## kn-constraint

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `TOGETHER`, `part/split.rs` | `64` | The joint rows of an island each of which costs what a contact row does (an estimate, from scene T6-engines'). | not moved yet |

## kn-couple-air-water

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `KEEPS`, `berth.rs` | `0.03` | The share of a squeeze's work that the fender's skin and the line's strands keep, as a damping over its stiffness, s (estimate). | none |
| `EIGHTH`, `cables.rs` | `Self { firm: Newtons::new(4.7e5), breaks: Newtons::new(8_900.0) }` | 1/8 inch of 7 × 19 galvanised steel: 5.0 mm² of wire at some 95 GPa as laid (an estimate), 2 000 lbf (MIL-DTL-83420). | more: `cables::tests::a_run_stretches_slackens_in_the_cold_and_parts`; less: `cables::tests::a_run_stretches_slackens_in_the_cold_and_parts` |
| `BAND`, `governor.rs` | `10.5` | How far off its speed the engine has it full open, rad/s: a hundred revolutions a minute, an estimate. | more: `governor::tests::oil_moves_the_blades_as_the_valve_lets_it`; less: `governor::tests::oil_moves_the_blades_as_the_valve_lets_it` |
| `LIGHT`, `governor.rs` | `Self { sweeps: CubicMeters::new(4.7e-4), stops: [Radians::new(0.05), …` | A light single's two blades: 47 mL for each tenth of a radian (an 85 mm piston, 83 mm a radian), an estimate. | more: `governor::tests::oil_moves_the_blades_as_the_valve_lets_it`, `governor::tests::without_oil_it_runs_fine_or_feathers`; less: `governor::tests::oil_moves_the_blades_as_the_valve_lets_it`, `governor::tests::without_oil_it_runs_fine_or_feathers` |
| `LAG`, `pitot.rs` | `(0.1, 2.0)` | How long the lines take to follow, s: open, and through the drain hole alone (estimates). | none |
| `REACHES`, `pitot.rs` | `0.3` | The share of the heater's power that reaches the lip (an estimate). | none |
| `SETTLES`, `swash.rs` | `0.05` | How long a freed control takes to settle on its spring, s. An estimate: a few turns of a light rotor. | none |
| `PITCH_RATE`, `swash.rs` | `5.0` | How stiff the run is, as the blade's natural rate in pitch on it over the rotor's speed: 5 a turn, among the 3 to 8 that helicopters' blades are built with (an estimate). | more: `swash::tests::a_hard_pull_at_speed_takes_the_collective_back`, `swash::tests::the_hand_holds_what_the_boost_does_not`; less: `swash::tests::the_hand_holds_what_the_boost_does_not` |

- `deice.rs`: Once in each round a valve fills them from the engine's air pump for some seconds, and the ice on them cracks off, if the tubes got to nearly their full pressure and the ice is stiff enough to crack: thin ice bends with them and stays, and some always does (FAA AC 23.1419-2D has residual ice after every cycle; how much is an estimate here).
- `deice.rs`: It melts the ice's foot, and the rest goes with the air: a fifth of the ice's own heat of melting is reckoned with (an estimate).
- `hull.rs`: That hold and fade are a choice. [`HullBody::estimated`] takes the added inertia from the hull's own sections by strip theory, and their wave radiation damping as Cummins memory ([`kn_hydro::radiation`]): each step its filters take the body's speed up and sideways and its turn rates and give back the force and moment of the waves it has made, faded with the added inertia.
- `plating.rs`: The slam's peak runs over a bay in milliseconds and is left out, as is the plate's ringing after it. - **The count.** A slam presses it once and lets it go, one cycle of that range by its weld's curve into Miner's sum ([`HotSpot`]). - **Cracked through,** it lets the sea in by a slit along its frame, as wide as the plate is bowed open: a tenth of its thickness (an estimate).
- `sheet.rs`: It has no body, so a lake costs nothing. - **Overloaded**, it breaks under the wheel that asks too much, half its characteristic length all round, where a loaded sheet's cracks run round it (an estimate: a loaded sheet cracks out from the load first and round it at a fraction of that length after).

## kn-couple-damage

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `DIGGER`, `centre_joint.rs` | `Self { seal: Seal::new(Meters::new(0.12), Meters::new(4e-4), Pascals::new(1e6), 1e-15), …` | A 20 t digger's: a 120 mm spool with 10 mm between its grooves, 0.06 mm to run in: the loose end of an H8/f7 fit (ISO 286-2). Its filled PTFE rings have 0.4 mm of squeeze and wear 10⁻¹⁵ m²/N, an estimate that gives clean ones the machine's ten thousand hours or so. | none |
| `SPREAD`, `nuts.rs` | `0.07` | How far a wheel's studs spread about their endurance, either way (an estimate: rolled threads scatter by some 5 to 10 %). | more: `tests::nuts::a_loose_truck_wheel_breaks_its_studs_one_after_another`; less: `tests::nuts::a_loose_truck_wheel_breaks_its_studs_one_after_another` |

- `roller.rs`: **Its drag** is `½ μ P d` (SKF, *Rolling bearings*, PUB BU/P1 17000, "Estimating the frictional moment": μ = 0.0015 for a deep-groove ball bearing in good order), up to ten times that as its film thins and metal meets metal (an estimate).
- `terminal.rs`: The metal lost there leaves `e^(−d / d₀)` of them, `d₀` = 17 µm: an estimate, set so that an earth strap's bare steel after three years of salted roads (ISO 9223's C4, 115 µm) is at 45 mΩ, about the least of the 50 to 500 the design gives a bad one.

## kn-couple-dust

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `THROWN`, `raise.rs` | `0.7` | How high a wheel throws its dust, m: a wake as high as the wheel itself (AP-42 sets no height; an estimate). | none |

## kn-couple-fire

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `PLAYS`, `blaze.rs` | `0.15` | How far off a flame still touches what it plays on, m (estimate: a flame flickers). | none |
| `VAPOUR`, `blaze.rs` | `1.0` | How far a cold liquid's vapour carries a flame back to it, m (estimate, for petrol's in little wind). | none |
| `VENTS`, `blaze.rs` | `2.0` | How far off a flame lights the gas a pack vents, m (estimate: a jet some metres long). | none |
| `OWN`, `blaze.rs` | `25e3` | What a burning thing's own flame puts back on it, W/m² (estimate, a cone calorimeter's range of 20 to 40 kW/m²). | none |
| `GONE`, `blaze.rs` | `0.5` | How much of a runaway cell's reactants is used up when its vent has let its gas go (estimate). | none |
| `SHELL`, `blaze.rs` | `40.0` | What a pack's case lets through, W/(m²·K) (estimate: a couple of millimetres of plastic or steel and the air behind it). | none |
| `FLAKES`, `timber.rs` | `1.0` | How many flakes that could light something a burning crown throws, by the kilogram of what burns (estimate: | none |
| `ASIDE`, `timber.rs` | `0.15` | How far sideways gusts throw one, as a share of the way (estimate, the sideways gusts of an open country's wind). | none |

## kn-couple-impact

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `NARROWS`, `intrusion.rs` | `0.4` | How flat a hose is pressed, over its outside, before its bore narrows, and when the bore is shut: its wall and its cords give first (`damage-wear-impacts.md` §6.2's 0.4 of its outside; the other an **estimate**, for a wall of a tenth). | more: `intrusion::tests::a_hose_is_pinched_and_then_cut`; less: `intrusion::tests::a_hose_is_pinched_and_then_cut` |

- `closure.rs`: The safety catch stands it ajar by about 6 mm at its edge (estimated from cars' doors).
- `nose.rs`: The dent holds the post sideways, first by friction and then by its walls; how soon is an **estimate**.

## kn-couple-machines

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `STILL`, `air_cooled.rs` | `0.05` | What fins lose to still air and by radiation, of their conductance at the rated flow (estimate). | more: `air_cooled::tests::a_flywheel_fan_carries_a_singles_heat_away`, `air_cooled::tests::what_stops_its_air_heats_it`; less: `air_cooled::tests::a_flywheel_fan_carries_a_singles_heat_away`, `air_cooled::tests::what_stops_its_air_heats_it` |
| `UNSHROUDED`, `air_cooled.rs` | `0.2` | The share of the fan's air that finds the fins with the shroud off (estimate). | none |
| `ENGAGES`, `air_tools.rs` | `10.0` | The torque at which a wrench's hammer begins to strike; under it the nut spins on with it, N·m (estimate). | none |
| `FROTH`, `cooling/steam.rs` | `0.03` | The coolant that gas on its way out of a full header carries with it, by volume at one atmosphere (estimate). | none |
| `DRY`, `cooling.rs` | `0.25` | The share of the circuit's volume that, gas instead of coolant, leaves the pump's eye dry (estimate). | none |
| `STILL`, `cooling.rs` | `0.08` | The wall's conductance to coolant that stands still, over its rated flow's (estimate). | none |
| `HEIGHT`, `cooling.rs` | `0.55` | How high the circuit stands from the bottom of the radiator to the top hose, m (estimate), and gravity. | more: `cooling::tests::a_low_hole_drains_by_itself_to_its_own_height`; less: `cooling::tests::a_low_hole_drains_by_itself_to_its_own_height` |
| `HEAD`, `cooling.rs` | `0.6` | The share of the circuit's coolant below its cylinder head, and the head of what stands over that in a full one, Pa (estimates: a header 0.3 m up). | none |
| `CUT`, `cooling.rs` | `(1e-4, 0.4)` | The hole the blades cut in the core, m² (estimate: a few tubes), and how far below the top hose, m. | none |
| `OIL`, `engine_room.rs` | `(870.0, 30e3, [450.0, 15.0])` | Its oil's density, kg/m³, its heat capacity with what it wets, J/K, and what cools it, W/K: its cooler in the water and its sump's skin (estimates, `docs/decisions.md` §609). | none |
| `BELT`, `engine_room.rs` | `([0.09, 2.5, 0.12, 1.8, 700.0], [1_000.0, 1_200.0], 35.0)` | Its belt: the crank's pulley's radius, m, the least wrap, rad, its mass, kg/m, its length, m, and its tension, N; the power its water pump takes at its rating and its alternator's, W; and how much warmer than outside the air under its hood is, K (estimates). | none |
| `EATS`, `engine_room.rs` | `50e-6` | The water that eats one injector away, m³ (estimate). | none |
| `PIPE`, `exhaust_line.rs` | `[70.0, 1.2, 0.0015]` | The pipe's gas speed at its rating, m/s, its length and its wall, m (estimates of usual practice). | none |
| `FILLS`, `fuel.rs` | `0.15e5` | The least pressure that fills the injection pump, Pa gauge (estimate). | more: `fuel::tests::a_dry_tank_leaves_air_that_has_to_be_bled` |
| `LOCKED`, `fuel.rs` | `0.10` | The share of gas that stops the injection pump moving any fuel (estimate). | less: `fuel::tests::a_dry_tank_leaves_air_that_has_to_be_bled` |
| `WAX`, `fuel.rs` | `(6.0, 0.02)` | How far below its plugging point the wax shuts the filter, K, and what it leaves open (estimates). | more: `fuel::tests::a_start_waits_for_the_rail_and_wax_shuts_the_filter` |
| `BOWL`, `fuel.rs` | `0.3` | The share of its filter's housing that the bowl under it is (estimate). | more: `fuel::tests::water_fills_the_bowl_and_then_goes_through` |
| `SETTING`, `fuel.rs` | `0.7` | The share of its lift pump's pressure that a petrol engine's injectors are sized at, by its regulator (estimate). | more: `fuel::tests::port_injectors_live_on_the_pump` |
| `HOLDS`, `fuel_heater.rs` | `(110.0, 1_450.0)` | What the burner and the casting hold, J/K (**estimates**: | less: `fuel_heater::tests::short_runs_choke_it_and_a_long_one_cleans_it` |
| `DEAD`, `fuel_heater.rs` | `0.3` | The share of its rated supply under which its electronics, its pump and its fan all stand still (estimate). | none |
| `GIVES`, `hand_tools.rs` | `0.02` | How far a lever gives before what holds it lets go, rad, and the least torque its spring is reckoned from, N·m (estimates: a handle's bend and the pump's own oil). | none |
| `DAMPS`, `hand_tools.rs` | `0.01` | A lever's damping over its stiffness, s (an estimate). | none |
| `RAM_DAMPS`, `hand_tools.rs` | `2e-2` | The ram's damping over its stiffness, s (an estimate). | none |
| `FEELS`, `load_limiter.rs` | `0.4` | How long its reading follows what the rams hold, s (estimate). | none |
| `MOUTH`, `lube.rs` | `0.1` | The sump's fill below which its pick-up's mouth comes out of the oil (estimate). | none |
| `AIR`, `mirror.rs` | `1.2` | Air's density, kg/m³, a blunt head's drag coefficient (a plate's, Hoerner, *Fluid-Dynamic Drag*, 1965), and how much of it swings (an estimate). | none |
| `CLAMPS`, `mirror.rs` | `0.5` | The share of the arm's stiffness its clamps leave it, tight, and its damping, of critical (estimates). | more: `mirror::tests::it_blurs_at_one_speed`, `mirror::tests::its_arm_is_a_cantilever`; less: `mirror::tests::its_arm_is_a_cantilever` |
| `LATCH`, `nozzle.rs` | `(0.12, 2.0)` | How long the port has to stay covered before the latch drops, s, and how many times faster it dries (estimates: a nozzle shuts off in a moment, and does not re-arm itself while the fuel runs back down). | none |
| `BATHES`, `raw_water.rs` | `0.2` | The share of the water's heat capacity that cools the vanes as it goes by (estimate). | none |
| `SHEDS`, `raw_water.rs` | `0.1` | How fast vanes too hot come off, 1/s: all of them in some ten seconds (estimate). | none |
| `GRIT`, `service.rs` | `8.0` | The dust past the filter that opens a cylinder's rings by the gap of a new set, kg for each cubic metre it sweeps (estimate: a 4.5 L engine is worn out by some 150 g of road dust, its rings five times their gap). | none |
| `SOOT`, `service.rs` | `0.02` | The share of the soot a cylinder makes that its blow-by carries to the oil, with new rings (estimate). | none |
| `IN`, `tank_air.rs` | `3e3` | The vacuum at which its cap lets air in and the pressure at which it lets it out, Pa (estimates: of the order caps are marked with, 0.03 bar and 0.1 bar). | more: `fuel::tests::a_blocked_cap_starves_the_engine`; less: `fuel::tests::a_blocked_cap_starves_the_engine` |
| `BREATHES`, `tank_air.rs` | `5.0` | How fast its valves bring it to where they shut, 1/s (estimate). | none |
| `ROLLED`, `tank_air.rs` | `0.5` | How far over it may lean before the ball shuts its cap: the cosine of 60° (estimate). | none |
| `RACK`, `ups.rs` | `Self { rating: 3_000.0, volts: Volts::new(230.0), inverter: 0.95, rectifier: 0.96, idle: …` | A 3 kVA supply for a rack of computers, eight 12 V batteries of 9 Ah in it (figures of the class; its losses are estimates). | more: `ups::tests::a_rack_rides_a_failure_on_its_battery`, `ups::tests::an_overload_stops_it`, `ups::tests::it_follows_its_mains`; less: `ups::tests::a_rack_rides_a_failure_on_its_battery`, `ups::tests::an_overload_stops_it` |
| `HOLDS`, `water_jet.rs` | `1_600.0` | How far a jet goes, in its own diameters, while the air takes a natural-log's share of its speed. **Estimate**: it puts a 38 mm jet at 30 m/s down some 50 m off, as such monitors are listed. | none |
| `COVERS`, `weigher.rs` | `0.8` | How much of the band a weighing has to cover to count: a real system weighs over the whole of it, and this leaves a little for the arms settling at either end (estimate). | more: `weigher::tests::a_machine_that_rocks_weighs_by_how_heavy_things_are`, `weigher::tests::a_steady_lift_weighs_the_load_in_the_bucket`, `weigher::tests::a_weighing_each_way_cancels_what_the_pins_take` |
| `CHILL`, `wet_air.rs` | `10.0` | How much air cools as it expands through a valve, K, the most water a valve's body keeps, kg, and the ice that shuts it, kg: the passages of a relay valve hold some 2 cm³ (estimates). | none |
| `FREEZES`, `wet_air.rs` | `1_800.0` | How long a valve's water takes to freeze, and its ice to melt, s (estimate: a kilogram of aluminium in moving air). | none |
| `WARMER`, `wet_air.rs` | `15.0` | How much warmer than the air outside the compressor's air reaches the dryer, K (estimate of some metres of line). | none |
| `SUMP`, `wet_air.rs` | `0.4` | The water that lies in a tank under its outlet, kg (estimate of a 20 L one lying down). | none |

- `air_cooled.rs`: What the makers print, and `docs/decisions.md` takes as **estimates**: the numbers of [`AirCooledSpec::single`].
- `air_tools.rs`: Estimates that give the 800 N·m such a wrench is sold by at 6.3 bar.
- `booster.rs`: A single diaphragm of `inches`, five to one: a family car's is ten (estimates of usual practice: a 30 mm stroke, a hose of 8 mm, an air valve that opens some 12 mm round).
- `clutch/iron.rs`: A* 236, 1956) `Nu = 0.36 √Re`, and `Nu = 0.015 Re^0.8 − 100 (r_c / r)²` once its rim is past `Re = 2.4 × 10⁵`; still air's 8 at the least (**estimate**).
- `cooling.rs`: The spec's numbers without a citation are estimates (`docs/decisions.md` §608).
- `def_tank.rs`: The heat its coolant line and its walls pass are **estimates** (`docs/decisions.md` §1167).
- `flex_hose.rs`: It lies in a ring of some 0.25 m under its own hand's pull, so it bends with some 1.5 N·m² (**estimate**).
- `fuel.rs`: The spec's numbers are estimates (`docs/decisions.md` §609).
- `jump.rs`: Each clamp on a clean post (an estimate).
- `nozzle.rs`: The sizes here are the ones the catalogue names for ISO 9158 petrol, ISO 9159 diesel and ISO 22241 urea spouts, as **estimates**: they are the diameters those standards are commonly quoted for, not ones read off the standards themselves.
- `service.rs`: The numbers marked so are estimates (`docs/decisions.md` §609).
- `service.rs`: New items for an engine that draws `air` kg/s at its rating, holds `sump` of oil and is filled with oil of these viscosities at 40 and 100 °C: a dry paper element of an estimated 2.5 kPa clean and 6 kPa spent that stops 99.9 % and holds 8 kg of dust for each kilogram of air a second.

## kn-couple-person

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `DRIVER`, `airbag.rs` | `Self { volume: 0.060, depth: Meters::new(0.30), face: SquareMeters::new(0.20), gas: …` | A driver's, in a steering wheel: 60 L, 0.30 m deep, 45 g of gas at 600 K, two vents of 35 mm (sizes of the class; estimates). | not moved yet |
| `AWAY`, `along.rs` | `10` | After how many steps of the world with no posture asked for what was laid out is left where it is (estimate: they were doing something else). | not moved yet |
| `WEBBING`, `belt.rs` | `Meters::new(1.2)` | The webbing's free length from anchor to occupant, each (estimate, `docs/decisions.md` §421). | not moved yet |
| `DAMPING`, `belt.rs` | `1.0e3` | The webbing's damping, N·s/m (estimate, §421). | not moved yet |
| `COMFORT`, `belt.rs` | `0.01` | The slack a comfort reel leaves at the chest, m, and how fast it winds in, m/s: estimates. | not moved yet |
| `LEGS`, `blow.rs` | `5_000` | How long legs that a stroke's current ran through will not carry, ms: a stun gun's cycle, which they answer to the same way (estimate). | not moved yet |
| `STAYS`, `blow.rs` | `0.3` | How long a push lasts on the torso before it pins a person, s: a blow does not (estimate). | not moved yet |
| `BRACE`, `brace.rs` | `2.0` | The brace's low-pass corner, Hz (estimate, §432): slower than the arms, so the lean does not chase the push's own jitter. | not moved yet |
| `MOST`, `brace.rs` | `0.35` | The most the equilibrium is moved ahead for a push, m (estimate, §432): a body leaning about 20°. | not moved yet |
| `HANG`, `climb/body.rs` | `0.15` | How far the hips hang out from the rungs' line, m (estimate, §447; the reduced climber's centre of mass hangs 0.25 m). | not moved yet |
| `LEAN_BACK`, `climb/body.rs` | `0.25` | How far the torso leans back from upright, away from the ladder, rad (estimate, §447): the shoulders farther from the rungs than the hips, so the arms reach the rungs without folding past their range. | not moved yet |
| `STRAIGHT`, `climb/body.rs` | `0.95` | The hips' distance from the feet, over the leg's length (estimate, §447). | not moved yet |
| `RISE`, `climb/body.rs` | `0.6` | The fastest the hips' target rises, m/s (estimate, §447). | not moved yet |
| `TIPTOE_REACH`, `climb/body.rs` | `0.98` | The farthest a holding leg reaches from its hip to its ankle, over its length (estimate, §447). | not moved yet |
| `HAND_APART`, `climb.rs` | `0.15` | Each hand's grip from the ladder's middle, m (estimate, §447): a 0.4 m wide ladder held near its stiles. | not moved yet |
| `FOOT_APART`, `climb.rs` | `0.10` | Each foot's hold from the ladder's middle, m (estimate, §447). | not moved yet |
| `BALL`, `climb.rs` | `0.6` | The ball of the foot ahead of the ankle, over the sole's length ahead of it (estimate, §447). | not moved yet |
| `OUT`, `climb.rs` | `0.08` | How far a moving limb's path bows out from the ladder at its middle, m (estimate, §447). | not moved yet |
| `FOOT_CAP`, `climb.rs` | `1200.0` | A foot's hold on a rung, each axis, N (estimate, §447): the body's weight and a half. | not moved yet |
| `FOOT_UP`, `climb.rs` | `2400.0` | A foot's hold on a rung upward, N (estimate, §447): the rung bears the foot by contact, so up it holds what the leg pushes, about three body weights (a landing's peak, which a push off a rung does not pass). | not moved yet |
| `NEAR_ENOUGH`, `climb.rs` | `0.2` | How near its rung a limb that has waited [`LATEST`] must be to take it, m (estimate, §447): the hand's last closing on a rung it is near, over its palm's width and a half. | not moved yet |
| `HAND_PATH`, `climb.rs` | `0.25` | The least time of a hand's path to its rung, s (estimate, §447): about a reach's time to a target 0.3–0.4 m away (Fitts' law at a rung's width; the reduced climber's 0.15 s is its plan at ease). | not moved yet |
| `FOOT_PATH`, `climb.rs` | `0.2` | The least time of a foot's path to its rung, s (estimate, §447). | not moved yet |
| `ARRIVED`, `climb.rs` | `0.10` | How near its rung a moving limb must come before it takes hold, m (estimate, §447). | not moved yet |
| `LATEST`, `climb.rs` | `0.5` | The longest a limb waits at the end of its path before it starts the path again, s (estimate, §447). | not moved yet |
| `CAR`, `column.rs` | `Self { holds: Newtons::new(6_000.0), stroke: Meters::new(0.15) }` | A car's (estimates of the class: | not moved yet |
| `RATE`, `crouch.rs` | `0.3` | How fast they go down and come up, m/s (estimate). | not moved yet |
| `BENT_MOST`, `crouch.rs` | `1.3` | The most with what their hands' work bends them as well, rad (an estimate). | not moved yet |
| `EDGE`, `drives.rs` | `0.4` | How far out of a sole's middle the load on it is counted on to go sideways, over the sole's width, and the least load, N (estimates). | not moved yet |
| `FACES`, `fall.rs` | `0.35` | How far from the way asked a person may face and still balance about it, rad (estimate, §711): a fall's twist. | not moved yet |
| `PLACING`, `getup.rs` | `0.4` | How long the hands are given to come beside the chest before the arms push, s (estimate: §4.4 gives the whole push-up 0.5–0.7 s). | not moved yet |
| `PUSHED`, `getup.rs` | `PLACING + 1.5` | How long into the push-up a push that has brought the body no higher for §4.4's 3 s is begun again, s (estimate). | not moved yet |
| `SETTLES`, `getup.rs` | `0.06` | The last part of [`PLACING`], s, which runs only once both hands are down and the body lies still, but for this share of its speed: a hand that cannot get down holds the push up for about a second (estimates, §711). | not moved yet |
| `PLACED`, `getup.rs` | `0.09` | How near its place a hand counts as down, m, after a fall onto the front and after a roll, whose hands come from farther and stop short on an edge or folded; and the centre of mass's speed under which the body lies still, m/s (estimates, §711). | not moved yet |
| `OUT`, `getup.rs` | `0.12` | Where each hand is placed: out from the shoulder, back from it toward the feet, and the wrist's height over the ground, m (estimates: a push-up's hands, the palm's thickness). | not moved yet |
| `CARRIED`, `getup.rs` | `0.1` | How high over its place a hand that is not yet over it, palm down, is carried there, m, how near counts as over it, m, and how level the palm is then, the cosine of its tilt (estimates, §711). | not moved yet |
| `HELD_UP`, `getup.rs` | `0.2` | How high over its wrist a shoulder is with the chest still off the ground, m, and how far over where it is each hand is aimed to let the chest down, the elbows giving out to the sides, m (estimates, §955). | not moved yet |
| `PAID_OVER`, `ground.rs` | `1.0` | The time over which the footprints' work is averaged into the drag, s: about two steps (estimate, §586). | not moved yet |
| `STIFFNESS`, `hands.rs` | `4.0e4` | A grasp's stiffness along each axis, N/m (estimate, `docs/decisions.md` §420): a hand's grip on a bar a few millimetres under a hundred newtons. | not moved yet |
| `TRIM_RATE`, `hands.rs` | `4.0` | How fast a reach's trim takes up the hand's miss, 1/s (estimate, §430). | not moved yet |
| `TRIM_NEAR`, `hands.rs` | `0.03` | How near its grip a hand must be before its miss is taken into the trim, m (estimate, §430). | not moved yet |
| `AIM_GAIN`, `hands.rs` | `2.0` | How far past its grip a hand near it is aimed, over its miss (estimate, §430). | not moved yet |
| `TRIM_MOST`, `hands.rs` | `0.05` | The most a reach is trimmed, m (estimate, §430). | not moved yet |
| `NEW_REACH`, `hands.rs` | `0.05` | A grip moved further than this in a step is a new reach, and its trim starts again, m (estimate, §430). | not moved yet |
| `THERE`, `hands.rs` | `0.05` | How near its grip a hand is there already, m: its way needs no looking at (estimate, #147). | not moved yet |
| `ARM`, `hands.rs` | `0.03` | How thick an arm's way is taken as, its radius, m: a wrist's (estimate, #147). | not moved yet |
| `CLOSES`, `haul.rs` | `0.03` | How near its grip a hand closes, m, and a hand's grasp at most, N along each axis (estimates). | not moved yet |
| `PACE`, `haul.rs` | `1.0` | The push's share of its most for each m/s the handle is slow, and how fast it grows by as much again, 1/s (estimates: a push is full in a second). | not moved yet |
| `BACK`, `haul.rs` | `0.08` | The furthest it leans back from what it lifts, m: no further than it comes back from by itself if the load is gone (an estimate, the heel being 0.06 behind the ankle). | not moved yet |
| `ASIDE`, `haul.rs` | `0.07` | And to one side: both feet stay on the ground (an estimate). | not moved yet |
| `CAP`, `hold.rs` | `0.05` | The share a row's torque cap may move before the row is set again: a foot's caps follow its load, which changes a little every step, and setting a row restarts its solve; a cap 5 % off changes no held posture, only how hard a push the foot takes before it rolls (estimate). | not moved yet |
| `BEARS`, `hold.rs` | `0.1` | The share of the weight under which a foot does not hold the body's turn with the other (estimate, §1501). | not moved yet |
| `DROPPING`, `land.rs` | `1.0` | The centre of mass's downward speed, m/s, past which a body with neither foot on anything crouches for its landing: about 5 cm of free fall (estimate, `docs/decisions.md` §404). | not moved yet |
| `AIR_LOWER`, `land.rs` | `0.06` | How far the hip is brought toward the ankle in the air, m: the knees bent about 40° (estimate, §404). | not moved yet |
| `AHEAD`, `land.rs` | `0.25` | How far ahead of the hips the feet reach for each m/s the body flies on, s, and at most, m (estimates, §1267). | not moved yet |
| `FORCE`, `land.rs` | `6.0` | The ground force the legs give under while absorbing, over the body's weight (estimate, §404). | not moved yet |
| `TRUNK`, `land.rs` | `0.5` | The trunk's lean ahead over the knees' bend (estimate, §404). | not moved yet |
| `LEAN_GAIN`, `land.rs` | `4.0` | How much further ahead the trunk leans for the capture point behind the standing law's quiet-stance point, rad/m (estimate, §404): without it, a landing that left the body drifting back fell back as the knees straightened. | not moved yet |
| `LEAN_MOST`, `land.rs` | `0.8` | The trunk's greatest lean, rad: 46° (estimate, §404); past it the trunk folded onto the thighs. | not moved yet |
| `STOPPED`, `land.rs` | `0.0` | The centre of mass's upward speed, m/s, at which the drop counts as stopped (estimate, §404). | not moved yet |
| `RISE`, `land.rs` | `0.8` | How long the knees take to come back straight from the deepest bend, s (estimate, §404). | not moved yet |
| `CROUCHED`, `land.rs` | `0.35` | The knees' bend past which the body counts as crouched for the fall machine's landing, rad: 20° (estimate, §404). | not moved yet |
| `DIP`, `leap.rs` | `0.26` | How far the hips dip before the push, m, and how fast, m/s: a countermovement (estimates). | not moved yet |
| `SWAYS`, `leap.rs` | `0.05` | The sway they still jump out of, m/s (estimate). | not moved yet |
| `LEFT`, `leap.rs` | `0.04` | The least way the push counts on having left, m: nearer the end it would ask for ever more (estimate). | not moved yet |
| `UNEVEN`, `leap.rs` | `0.15` | How unevenly the two legs share the push at most (estimate). | not moved yet |
| `WIDEST`, `leg.rs` | `0.52` | The most the hip is turned out or in to reach the ankle's sideways place, rad: 30° (estimate, `docs/decisions.md` §361). | not moved yet |
| `TURNS`, `lod.rs` | `core::f64::consts::FRAC_PI_4` | The fastest a near person turns their heading, rad/s: a quarter turn in two seconds, two walking steps or three (an estimate). | not moved yet |
| `LEAST_WAY`, `lunge/carry.rs` | `0.05` | The least way over the front foot the rise is spread along, m (estimate, `docs/decisions.md` §539). | not moved yet |
| `NEARLY_STRAIGHT`, `lunge/carry.rs` | `0.005` | How far short of straight the rear leg is held, how short the leg must run and how far the heel must have risen for the foot to stand on its toes, m and rad (estimates, §539). | not moved yet |
| `NEAREST`, `lunge/carry.rs` | `0.05` | The farthest the hips are asked from where they stand, m (estimate, §539). | not moved yet |
| `SMOOTHING`, `lunge/limbs.rs` | `12.0` | The ankle torques' low-pass corner, Hz (estimate, `docs/decisions.md` §539). | not moved yet |
| `REACHED`, `lunge/limbs.rs` | `0.03` | The same press for the foot stepping up under the body, m (estimate, §539). | not moved yet |
| `HEEL_HIGHEST`, `lunge/limbs.rs` | `0.9` | The heel's highest asked over the toes, rad: past it only as far as the foot already stands (estimate, §539), and the highest while the toes are pressed back for the ground. | not moved yet |
| `ARM_OUT`, `lunge/limbs.rs` | `0.97` | The share of its length at which an arm lets go of the ground (estimate, §539). | not moved yet |
| `HANGS`, `lunge/limbs.rs` | `0.2` | The lean over which an arm that has let go hangs down rather than along the trunk, rad (estimate, §539). | not moved yet |
| `BEHIND`, `lunge/phase.rs` | `0.12` | How far behind the front ankle the centre of mass may stand when the rear foot lifts, m (estimate, §539). | not moved yet |
| `SINKING`, `lunge/phase.rs` | `0.15` | The fastest the centre of mass may sink when the rear foot lifts, m/s (estimate, §539). | not moved yet |
| `LONGEST`, `lunge/phase.rs` | `3.0` | The longest the weight is given to pass before the rear foot lifts anyway, s (estimate, §539). | not moved yet |
| `SCUFFS`, `lunge/phase.rs` | `0.35` | The heel's height over the toe, as a pitch, over which a touch on the way is the toe's scuff, rad (estimate, §539). | not moved yet |
| `PLACED`, `lunge/phase.rs` | `0.8` | The share of its way over which the rear foot's landing still follows the capture point (estimate, §539). | not moved yet |
| `LANDS_FROM`, `lunge/phase.rs` | `0.5` | The share of a foot's way before which a touch is a scuff (estimate, §539). | not moved yet |
| `STANDS`, `lunge/phase.rs` | `[0.05, 0.1, 0.05]` | How near its height, how still and how upright the body is when the standing law takes over: m, m/s, rad (estimates, §539). | not moved yet |
| `CENTRED`, `lunge/phase.rs` | `0.04` | How near the middle between the feet the capture point is then, across the heading and behind it, m (estimate, §539): from its heels the body cannot set off, and on one foot the other, light, would be dragged by its leg as the standing law straightens it. | not moved yet |
| `PAST_NOSE`, `lunge/place.rs` | `0.03` | How far past a step's nose the rear foot's heel is brought, m, over its lag behind its way (estimate, `docs/decisions.md` §539). | not moved yet |
| `HIGHEST`, `lunge/place.rs` | `0.12` | How far over the higher end of its way the rear foot rises, m (estimate, §539). | not moved yet |
| `FARTHER`, `lunge/place.rs` | `1.5` | How much farther than the capture point's way past the front toes the rear foot lands (estimate, §539). | not moved yet |
| `FARTHEST`, `lunge/place.rs` | `[0.45, 0.2]` | The farthest the rear foot lands past its place beside the front one, along and across, m (estimates, §539). | not moved yet |
| `OUTSIDE`, `lunge/place.rs` | `0.04` | How far outside both feet the capture point stands before the lunge gives way to a step, m (estimate, §539). | not moved yet |
| `SOLE_FRICTION`, `lunge/push.rs` | `0.5` | The friction the soles are asked for, under the boots' own 0.7 on dry concrete, so they do not slide (estimate, `docs/decisions.md` §539), and the palms', less. | not moved yet |
| `TURNED`, `lunge/push.rs` | `8.0` | The inertia the pelvis's spring turns, kg·m², world: about the trunk's about the hips (estimate, §539), and about the upright, turning on the spot, the trunk's and the thighs' (estimate, §582). | not moved yet |
| `HARDEST`, `lunge/push.rs` | `8.0` | The greatest acceleration asked of the body, m/s² (estimate, §539). | not moved yet |
| `DOWN`, `lunge/push.rs` | `0.03` | How near over its place the front ankle counts as standing there, m (estimate, §539). | not moved yet |
| `AHEAD`, `lunge/start.rs` | `0.2` | The least a deep step's foot lands ahead of the other for its landing to be a lunge, m (estimate, `docs/decisions.md` §583). | not moved yet |
| `DRIFTS`, `lunge/start.rs` | `0.1` | The speed to the right past which a rise steps up with the left foot, m/s (estimate, §711). | not moved yet |
| `LETS_GO`, `mantle.rs` | `0.15` | How long both hands may be off the edge meanwhile, s: a palm that shifts its hold (estimate). | not moved yet |
| `FEELS`, `occupant.rs` | `0.02` | Over what the cab's acceleration is felt, s: a retractor's ball takes some milliseconds to roll (estimate). | not moved yet |
| `CALM`, `occupant.rs` | `(0.1, Seconds::new(2.0))` | Under what it is calm, g, for how long, s, and how near its place the pelvis has to be then, m and rad (estimates). | not moved yet |
| `LEANS`, `occupant.rs` | `Radians::new(0.3)` | How far they lean after what they reach for (estimate: what a belt lets out). | not moved yet |
| `FEET`, `rail.rs` | `0.04` | How far the feet alone carry the lean, m (estimate, §636): within the heels' reach behind the quiet-stance point. | not moved yet |
| `HANDS`, `rail.rs` | `300.0` | The most both hands together push or pull along, N (estimate, §636): a braced two-hand pull's sustained band (`person-motion-interaction.md` §2.2). | not moved yet |
| `RADIUS`, `reduced.rs` | `0.2` | The capsule's radius, m (estimate: about the shoulders' half width). | not moved yet |
| `STIFFER`, `reduced.rs` | `4.0` | The tilt rows' stiffness over the toppling stiffness `M g h` (estimate). | not moved yet |
| `MOST_MOMENT`, `reduced.rs` | `600.0` | The most the balance's wrench may be, N·m (estimate: about the ankles' and hips' strength together). | not moved yet |
| `TURN_DAMPING`, `reduced.rs` | `200.0` | The turn's damping, N·m·s/rad (estimate). | not moved yet |
| `FREQUENCY`, `rig/gains.rs` | `2.5 * core::f64::consts::TAU` | The drives' natural frequency, rad/s: 2.5 Hz (estimate, `docs/decisions.md` §345). | not moved yet |
| `SWING_FREQUENCY`, `rig/gains.rs` | `6.0 * core::f64::consts::TAU` | A swinging leg's drives' natural frequency on the leg alone, rad/s: 6 Hz (estimate, `docs/decisions.md` §361), so a 0.2 s swing is tracked; the hip's torque cap bounds it well before this matters. | not moved yet |
| `BOOT`, `rig.rs` | `Material { friction: 0.7, ..Material::RUBBER }` | A boot's sole on a dry hard floor: its own friction coefficient, so that with a floor of 0.7 the pair is 0.7 (`kn-physics` takes the geometric mean): estimate (`docs/decisions.md` §345). | not moved yet |
| `CLOTHED`, `rig.rs` | `Material { friction: 0.5, ..Material::RUBBER }` | Clothed limbs on the ground: estimate (`docs/decisions.md` §345). | not moved yet |
| `RESTS`, `roll.rs` | `0.1` | How long the body lies in the last before it pushes itself up, s (estimate, §711). | not moved yet |
| `CARRIED`, `roll.rs` | `0.7` | The gravity left in water under which the crawl does the turning, over the whole (estimate, §962). | not moved yet |
| `AGAIN`, `roll.rs` | `1.5` | How long after its last pose the body has to come onto its front, still or by pushing itself round, before the roll is begun again, s (estimate). | not moved yet |
| `REACH`, `roll.rs` | `[0.35, 0.7, 1.05, 1.4, 1.75]` | How far to a side the ground is looked for before rolling there, m, and how far under the body's middle it has to be found, m (a roll goes about a metre; estimates, §963). | not moved yet |
| `SETTLED`, `run/push.rs` | `0.6` | The share of the contact after which the push runs on as it is (estimate). | not moved yet |
| `EARLY`, `run/push.rs` | `0.35` | The most the push's second harmonic is of its first: how far its peak moves forward or back in time (estimate). | not moved yet |
| `MOST`, `run/push.rs` | `3.5` | The most a leg pushes, over the body's weight (estimate). | not moved yet |
| `GIVES`, `run/push.rs` | `(0.05, 0.1)` | The leg's drives while it pushes: a share of their stiffness and a damping ratio that only steady it (estimates). | not moved yet |
| `RIGHTS`, `run/push.rs` | `(940.0, 300.0)` | What rights the trunk, N·m/rad and N·m·s/rad, and the most of it, N·m; the most a sole twists, m of its load (estimates). | not moved yet |
| `STOPS`, `run.rs` | `1.7` | The speed under which a run that stops becomes a walk, m/s (estimate; | not moved yet |
| `TURNS`, `run.rs` | `(2.5, 1.5)` | The push across the heading that a turn takes, m/s² (estimate: a quarter of the weight), and the fastest turn, rad/s. | not moved yet |
| `SEES`, `run.rs` | `3.0` | How far ahead they look, m, besides what they take to stop in, how close together, m, and the steepest slope between two looks that is still a slope (a third of a stair's riser over a boot's length; estimates). | not moved yet |
| `TIPS`, `run.rs` | `0.9` | Tipped further than this from upright, rad, or lower than this over its standing height, the body falls (estimates). | not moved yet |
| `AHEAD`, `scramble.rs` | `0.78` | How far ahead of the feet the hands go, level, and how far out from the middle hands and feet are, m (estimates). | not moved yet |
| `HIPS`, `scramble.rs` | `0.80` | The hips over the feet, m over the leg's length, and ahead of them, m; the pelvis's lean forward and the trunk's further one, rad (estimates). | not moved yet |
| `RISES`, `scramble.rs` | `0.36` | How much higher the hands are than the feet where the leans are as those say, m, and how much more the pelvis leans for each metre less, rad (the trunk half as much; estimates). | not moved yet |
| `LOWER`, `scramble.rs` | `0.1` | And how much lower the hips are then, over the leg's length for each metre (estimate). | not moved yet |
| `CLEAR`, `scramble.rs` | `0.6` | How far behind their toes the edge is where they get up, m: a step back and some (estimate). | not moved yet |
| `TIPPED`, `scramble.rs` | `0.40` | How far the weight is to one side of the feet once they have tipped over, m (estimate: well outside of the hands). | not moved yet |
| `LEVEL`, `scramble.rs` | `0.05` | How steep the ground may still be where they get up, rise over run (estimate). | not moved yet |
| `BACKS`, `scramble.rs` | `0.10` | How far back the hips go on the way down, m, so that the weight stays over the feet until the hands are there (estimate). | not moved yet |
| `OVER_SOLES`, `scramble.rs` | `0.10` | Where over the soles the weight is kept meanwhile, m ahead of the ankles, how far the hips go for each metre that it is off, and at most, m (estimates). | not moved yet |
| `DAMPS`, `scramble.rs` | `0.50` | How far the hips are moved against the body's sway to the side, m for each m/s, and at most, m (estimates: at 0.15 the sway grows as the ground flattens; over an edge 14 of 24 tipped at 0.3, 3 at 0.4 and none at 0.5, §1501). | not moved yet |
| `BENDS`, `scramble.rs` | `1.4` | How long bending down to it takes, s; a cycle of all four limbs, s, and the share of it that each moves (estimates). | not moved yet |
| `PACE`, `scramble.rs` | `0.15` | How fast they go on, m/s level (an estimate: a slow scramble). | not moved yet |
| `ARRIVES`, `scramble.rs` | `0.7` | The share of its time after which a moving limb is over its next hold: the drives come after (estimate). | not moved yet |
| `AHEAD_OF_FEET`, `scramble.rs` | `0.08` | How far the body may be ahead of its feet, m, before it goes on slower, and how much more stops it (estimates). | not moved yet |
| `CLIMBS`, `scramble.rs` | `0.05` | How fast they go up at most, m/s (an estimate: at 0.08 they tip over sideways after 15 s on 25° to 30°). | not moved yet |
| `LIFTED`, `scramble.rs` | `0.12` | How high a hand or foot is lifted over the slope on its way, m, and how far the body leans over the foot that stays (estimates). | not moved yet |
| `LEADS`, `scramble.rs` | `0.05` | How much of a cycle the lean goes ahead of the feet, for the body follows it (estimate). | not moved yet |
| `CORRECTS`, `scramble.rs` | `0.6` | How much further the body is asked to go than it still has to, over that, and at most, m (estimates): the drives give under the load that they are not told of. | not moved yet |
| `PALM`, `scramble.rs` | `0.03` | The palm's grip point over what it lies on, m (estimate: half a palm). | not moved yet |
| `HANGS`, `scramble.rs` | `0.03` | How far over its hold a limb is seen to hang, m (estimate). | not moved yet |
| `TIPS`, `scramble.rs` | `0.15` | How far a foot tips up toward the slope, rad: what is left of the ankle's range under a shank that leans forward (estimate). | not moved yet |
| `SHOULDER`, `seat.rs` | `0.52` | The shoulders' flexion once seated, rad (estimate, §449): the upper arms 30° forward of hanging. | not moved yet |
| `ELBOW`, `seat.rs` | `1.05` | The elbows' flexion once seated, rad (estimate, §449): the forearms over the thighs. | not moved yet |
| `RESTING`, `seat.rs` | `0.25` | How stiffly seated legs hold their shape, over a standing leg's springs: a quarter, so feet that stand a few centimetres off neither prop the thighs up nor hang from them (estimate, §587). | not moved yet |
| `FORWARD`, `seat.rs` | `0.5` | The trunk's forward lean at the middle of sitting down, rad (estimate, §449): about 30°, the trunk flexion of rising from a chair at seat-off (Schenkman et al. | not moved yet |
| `RAISED`, `slide.rs` | `0.61` | How far each knee is up off the line from the hip to the ankle, seen from the slope: the thigh's angle over it and the shank's under it, rad (estimate: | not moved yet |
| `BACK`, `slide.rs` | `0.30` | The trunk's lean back from square to the slope, and so of the hands behind, rad (estimate: | not moved yet |
| `ARMS`, `slide.rs` | `[0.75, 0.30, 0.25]` | The arms: down and back from the trunk, out from it, and the elbows' bend, rad (estimates). | not moved yet |
| `SITS`, `slide.rs` | `0.7` | How long sitting down into the slope takes, s (estimate: half a second faster than onto a chair, for the slope behind is near). | not moved yet |
| `GIVES`, `slide.rs` | `0.5` | The drives' share of their standing stiffness, sat down: enough to keep the knees bent, not to throw the body over a bump (estimate). | not moved yet |
| `STEEPEST`, `slope.rs` | `core::f64::consts::FRAC_1_SQRT_2` | The steepest a face is, as the upright part of its normal, that counts as ground to lie on: 45° (estimate). | not moved yet |
| `FARTHEST`, `slope.rs` | `0.25` | The farthest the foot that steps up is moved from where it was first to land, along and across, m (estimate). | not moved yet |
| `FOLLOWS`, `slope.rs` | `0.8` | The share of its way over which its place still follows the body (estimate, §539's). | not moved yet |
| `LOOSE`, `snag.rs` | `Meters::new(0.035)` | How far a work sleeve hangs off an arm: 380 mm round against the arm's 270 (an estimate from sizes). | not moved yet |
| `RUBS`, `snag.rs` | `Seconds::new(0.02)` | The share of its spring's force that its threads' friction adds at a unit strain rate, s (an estimate). | not moved yet |
| `ANTICIPATION`, `stand.rs` | `0.8` | The share of the weight the swing foot is pressed with while a step is called (estimate, §361). | not moved yet |
| `SIDE_REACH`, `stand.rs` | `0.4` | How far out past its ankle, over the sole's width, a foot's centre of pressure may go across the heading: the swing's 0.4 (estimate, §361). | not moved yet |
| `LEAN_MOST`, `stand.rs` | `0.34` | The sideways lean's largest sine, the legs' tilt then 20° (estimate, §376). | not moved yet |
| `LEAN_FROM`, `stand.rs` | `0.7` | The share of the feet's reach across (ankle to the outer foot's edge) within which the sideways law's ask lets the legs come back upright (estimate, §376). | not moved yet |
| `LEAN_RATE`, `stand.rs` | `0.2` | How fast the legs' lean carries the centre of mass across, m/s (estimate, §376): the truck's 0.2 m in 1 s, slow enough that the light foot barely slides under a sway. | not moved yet |
| `SMOOTHING`, `stand.rs` | `8.0` | The ankle torques' low-pass corner, Hz: estimate (`docs/decisions.md` §345). | not moved yet |
| `PIKE`, `stand.rs` | `60.0` | How far the hips flex in the hip strategy, degrees: estimate, past §2.1's low end of 40° (`docs/decisions.md` §346). | not moved yet |
| `STILL`, `stand.rs` | `0.05` | The support's acceleration under which it keeps still, m/s² (estimate, §1221). | not moved yet |
| `PIKE_TIME`, `stand.rs` | `0.25` | How long the hips hold the pike, s: estimate (§346). | not moved yet |
| `DEEP`, `step/deep.rs` | `0.227` | The centre of mass's lean over the stance ankle past which a capture step ahead is a deep one, rad: 13° (estimate, `docs/decisions.md` §583). | not moved yet |
| `DEEPEST`, `step/deep.rs` | `0.46` | The same past which it is one of the deepest, rad: 26° (estimate, §583). | not moved yet |
| `NEAR`, `step/deep.rs` | `0.05` | How near its place along the heading the foot comes before it is lowered, m (estimate, §583). | not moved yet |
| `LOWERING`, `step/deep.rs` | `0.04` | How long it takes to come down, s (estimate, §583). | not moved yet |
| `LEVEL`, `step/gait.rs` | `0.01` | The ground's rise over its run that a step takes for level, and from which it is no ground to step on (estimates, §1221). | not moved yet |
| `CLEARANCE`, `step/swing.rs` | `0.05` | How high the raised foot's ankle is aimed over its height standing, over the stature: 9 cm at 1.755 m (estimate, `docs/decisions.md` §361). | not moved yet |
| `CLEAR`, `step/swing.rs` | `0.5` | The share of its clearance the raised foot must reach before the knee reaches out (estimate, §378). | not moved yet |
| `PRESS`, `step/swing.rs` | `0.02` | How far below its standing height the ankle is aimed as the foot comes down, so it meets the ground, m (estimate, §361). | not moved yet |
| `TUCK`, `step/swing.rs` | `0.87` | The knee's least bend while the hip swings, rad: 50° (estimate, §361). | not moved yet |
| `NEAR`, `step/swing.rs` | `0.1` | How near its target a joint must come before the swing's next phase, rad (estimate, §361). | not moved yet |
| `OVER`, `step/swing.rs` | `0.03` | How near over its target, on the ground plane, the free ankle must come before it is lowered, m (estimate, §361). | not moved yet |
| `LOWERING`, `step/swing.rs` | `0.1` | How long the foot takes to come down from its clearance onto the ground, s: the place it is lowered from is its ankle carried on this long at its speed (estimate, `docs/decisions.md` §366). | not moved yet |
| `SIDESTEP`, `step/swing.rs` | `0.02` | How much farther apart than they stood a capture step sets the feet for it to be one to the side, m (estimate, §1221). | not moved yet |
| `RISE`, `step/swing.rs` | `0.4` | How long the stance knee takes to come back straight from the dip a capture step's landing leaves it in, s (estimate, `docs/decisions.md` §375). | not moved yet |
| `RISING`, `step/swing.rs` | `0.1` | The centre of mass's rise over its support past which the stance knee's return to straight waits, m/s (estimate, `docs/decisions.md` §428). | not moved yet |
| `SETTLED_RISE`, `step/swing.rs` | `0.1` | The centre of mass's vertical speed under which the body counts as settled on the stance leg, m/s (estimate, §375). | not moved yet |
| `INWARD`, `step/swing.rs` | `0.75` | How far toward the closing foot, over the stance sole's sideways reach, the capture point is held while it closes up (estimate, §375). | not moved yet |
| `SINK`, `step/swing.rs` | `0.12` | The most the stance knee bends to bring the hip down for a capture step's foot to reach the ground, m of the hip's height (estimate, §378). | not moved yet |
| `SINK_RATE`, `step/swing.rs` | `0.5` | How fast the hip is brought down or let back up for it, m/s (estimate, §378). | not moved yet |
| `LATE`, `step/swing.rs` | `1.5` | When the foot is lowered at the latest, over the planned swing (estimate, §361). | not moved yet |
| `TUCK_LONGEST`, `step/swing.rs` | `1.25` | The longest the free foot stays tucked, waiting to clear the ground, before the knee reaches out anyway, over the planned swing (estimate, `docs/decisions.md` §403). | not moved yet |
| `SHORT`, `step/swing.rs` | `0.10` | How far short of the capture point a step back lands, m: a straight leg's touchdown takes about this much of the capture point's lead away, which the point-mass pendulum does not have (estimate, §361). | not moved yet |
| `SHORT_AHEAD`, `step/swing.rs` | `0.055` | How far short of it a step ahead lands, m: less, since the stance heel now lifts at the end of the ankle's range and the body rolls over the toes, carrying the capture point further than over a flat foot (estimate, §400). | not moved yet |
| `LEAN`, `step/swing.rs` | `1.5` | How far the aim leans against the free foot's miss on the ground plane as it reaches and comes down, over the miss (estimate, §361). | not moved yet |
| `SHIFT_LEAST`, `step/swing.rs` | `0.2` | The least time the weight takes to shift onto the front foot after a capture step, s (estimate, §361). | not moved yet |
| `SHIFTED`, `step/swing.rs` | `0.02` | How near the stance foot's quiet-stance point the capture point must come before the rear foot closes up, m (estimate, §361). | not moved yet |
| `LONGEST_SHIFT`, `step/swing.rs` | `1.0` | The longest the weight may take to shift before the rear foot closes up anyway, s (estimate, §361). | not moved yet |
| `LEADS`, `stoop.rs` | `0.12` | How far a hand leads the tool it is driving, m: the arm reaches for where the tool is going, not where it is, and the grip carries it along (an estimate, §1116). | not moved yet |
| `SPARE`, `stoop.rs` | `0.04` | How much of an arm is left over once the trunk is bent, m, and the most the trunk bends, rad (estimates). | not moved yet |
| `BACK`, `stoop.rs` | `0.4` | How far the back bends before the hips do, how far they do at most, rad, and how fast, rad/s (estimates). | not moved yet |
| `TURNS_AT`, `stoop.rs` | `6.0` | How fast a joint of an arm at work is turned at most, rad/s: about what a quick reach turns the elbow at (an estimate). | not moved yet |
| `STIFFER`, `stoop.rs` | `4.0` | How much stiffer an arm is held with a tool in its hand (an estimate: a kilogram beyond the wrist where the hand is half of one). | not moved yet |
| `STIFFNESS`, `stop.rs` | `1_500.0` | The stop's stiffness past the end of the range, N·m/rad: an ankle carrying half the body leaning on its toes (about 80 N·m) goes 3° past it (estimate; a joint's passive moment rises steeply at the end of its range, Riener & Edrich, *J. | not moved yet |
| `DAMPING`, `stop.rs` | `200.0` | Its damping, N·m·s/rad (estimate: about two fifths of critical on half the body's inertia about the ankle, some 37 kg·m²). | not moved yet |
| `BENT`, `stop.rs` | `10.0 * core::f64::consts::PI / 180.0` | How much further the ankle dorsiflexes with the knee bent and the gastrocnemius slack than with it straight, rad (estimate, 10°: the knee-bent, weight-bearing lunge measure of ankle dorsiflexion reads well past the knee-straight one; | not moved yet |
| `SLACK_KNEE`, `stop.rs` | `60.0 * core::f64::consts::PI / 180.0` | The knee's flexion by which the gastrocnemius is slack and the ankle has all of [`BENT`], rad (estimate, 60°). | not moved yet |
| `REMEMBERS`, `support.rs` | `0.15` | How long the support is taken to go on as it did once no foot bears on it, s: a two-footed hop's flight, 0.1 s at the longest seen (estimate, §1509). | not moved yet |
| `FLOATS`, `swim.rs` | `0.6` | How deep it stands over the lowest of someone who has gone over in it for them to swim, m, and the cosine of the trunk's tilt from which they have gone over (estimates, §960). | not moved yet |
| `SHOAL`, `swim.rs` | `1.30` | How deep it stands over a swimmer's feet, upright and on the bottom, for them to stand there, m (estimate, §960). | not moved yet |
| `SETS_OFF`, `swim.rs` | `0.1` | The speed asked over which the swimmer swims along instead of treading water, m/s (estimate, §960). | not moved yet |
| `WADES`, `swim.rs` | `1.0` | The depth, for the reference's stature, where the crawl ends and the legs go down to the bottom, m: for one swimming along (estimate, §960), and for one who goes nowhere (tried, §962). | not moved yet |
| `OWN`, `swim.rs` | `0.5` | How far the trunk lies over for its way along the ground to be a heading, as the sine of its tilt (estimate, §962). | not moved yet |
| `UPRIGHT`, `swim.rs` | `0.8` | How upright a swimmer is, as the cosine of the trunk's tilt, to stand on the bottom (estimate, §960). | not moved yet |
| `ELBOW`, `swim.rs` | `0.3` | How far the elbows point to the back and down for one out to the side (estimate, §960). | not moved yet |
| `CLOSES`, `tool.rs` | `0.03` | How near its handle a hand closes, m (an estimate). | not moved yet |
| `LEVEL`, `uneven.rs` | `0.005` | The difference in the feet's grounds under which the ground counts as level, m (estimate, `docs/decisions.md` §417). | not moved yet |
| `TURN_ON`, `uneven.rs` | `0.75` | The share of the pelvis's turn about the vertical from the heading by which the hips' targets are set further on (estimate, `docs/decisions.md` §469): | not moved yet |
| `STRAIGHT`, `uneven.rs` | `0.995` | The share of the leg's length the straighter leg is held to, so neither knee locks (estimate, §417). | not moved yet |
| `LOOKS`, `walk/careful.rs` | `1.0` | How far ahead they look for it, m, and as much farther over their speed, s: a walk takes a step and a half to stop (estimates, §966). | not moved yet |
| `FROM`, `walk/down.rs` | `0.03` | The pitch down at which walking down begins, and the further pitch at which it is whole (estimates, §800). | not moved yet |
| `HANGS`, `walk/hangs.rs` | `0.06` | How high the toe hangs over the ground, m, before the rear foot counts as off it on ground that rises no more than [`SLOPED`], rise over run; from [`STEEP`] on, not at all. On ground that rises less than [`LEVEL`] it never does: a walk there rolls off its toes and keeps its cadence (estimates). | not moved yet |
| `APPROACH`, `walk/high.rs` | `0.52` | How far behind a high step's nose the footfall before it is placed at the most, ankle to nose, m (estimate, `docs/decisions.md` §468): with the body held over that foot, the swing foot's ankle stands about 0.2 m ahead of the hip as its toe passes the nose, so its shank is no further from upright than the ankle's dorsiflexion. | not moved yet |
| `HOLD`, `walk/high.rs` | `1.2` | How far toward the stance toe, over the sole's reach ahead of the ankle, the capture point is held while a high step's foot swings up (estimate, §468). | not moved yet |
| `FACE_SPACING`, `walk/high.rs` | `0.05` | How far ahead a high step's face is looked for, as probes of the ground this far apart, m (estimate, §539): two steps of a brisk walk. | not moved yet |
| `BEHIND_PROBES`, `walk/high.rs` | `6` | How far behind the body a face still holds the pace, as such probes: 0.3 m, a tread's length, so a flight's last step is taken as the others were (estimate, §585). | not moved yet |
| `LEAST_FACE`, `walk/high.rs` | `0.1` | The lowest face the walk slows for, m: under a stair's 150 mm riser and over a doorstep (estimate, §585). | not moved yet |
| `LEVEL`, `walk/high.rs` | `0.05` | The most a footfall may rise or fall and still count as on its stance foot's level, m (estimate, §468). | not moved yet |
| `NEAR_ENOUGH`, `walk/high.rs` | `0.05` | How much farther than [`APPROACH`] from its nose a high step is still taken, m (estimate, §539). | not moved yet |
| `LEAST_APPROACH`, `walk/high.rs` | `0.1` | The shortest step taken to hold a footfall back from a high step, m (estimate, §468). | not moved yet |
| `STEPS`, `walk/lift.rs` | `Climb { gentle: 0.12, steep: 0.20, slow_less: [0.0; 2], bent: 0.08, rises: 0.35, …` | Up a step's face or a stair, and on level ground (estimates, §441 and §585; about 6.8° and 11.3°, read ankle to ankle; bent past about 45°, for a walk's own landing bends it less). | not moved yet |
| `UNEVEN`, `walk/lift.rs` | `0.02` | How far off one line the ground ahead may lie to count as a slope, not steps, m (estimate, §960). | not moved yet |
| `ACCELERATION`, `walk/lift.rs` | `2.0` | How fast its rate may change, m/s² (estimate, §441). | not moved yet |
| `DOWN_RATE`, `walk/lift.rs` | `1.0` | The fastest it shrinks walking down, m/s, and how fast its rate may change there, m/s² (estimates, §800). | not moved yet |
| `LEAN_MOST`, `walk/lift.rs` | `0.35` | The most it leans, rad: 20° (estimate, §441). | not moved yet |
| `LEAN_RATE`, `walk/lift.rs` | `0.5` | How fast the lean changes, rad/s (estimate, §441). | not moved yet |
| `LEVEL`, `walk/line.rs` | `0.05` | The rise over a step's run from which the feet go where the ground has them (estimate). | not moved yet |
| `SAME`, `walk/line.rs` | `0.99966` | The cosine of the turn from which a walk is on another line: a degree and a half (estimate). | not moved yet |
| `PACE_FROM`, `walk/pace.rs` | `2` | The footfalls after which the walk's own speed is read for its pace (estimate, §503). | not moved yet |
| `PACE_TIME`, `walk/pace.rs` | `1.0` | The time over which the walk's own speed is low-passed, s: about two steps (estimate, §503). | not moved yet |
| `PACE_GAIN`, `walk/pace.rs` | `3.0` | How much faster the cadence is set than asked, over the shortfall of the walk's own speed (estimate, §503). | not moved yet |
| `PACE_MOST`, `walk/pace.rs` | `1.4` | The fastest the cadence is set, over the speed asked (estimate, §503). | not moved yet |
| `PACE_FASTEST`, `walk/pace.rs` | `1.45` | The fastest the cadence is set by the pace, m/s (estimate, §503): past it the boost tipped the walk over (asked 1.5 m/s, the cadence at 1.1 of it, fell; with no boost the walk reaches 1.31 m/s there and stands). | not moved yet |
| `PACE_LEVEL_WET`, `walk/pace.rs` | `0.02` | The same in water: level ground only (estimate, §503). | not moved yet |
| `STILL`, `walk/spot.rs` | `0.1` | How still, m/s, the body is before the first foot lifts (estimate, §582), and how long both feet stand between one step and the next, s (searched, §582). | not moved yet |
| `OFF`, `walk/spot.rs` | `0.03` | How far inside a foot the capture point has come before that foot lifts, m (estimate, §582). | not moved yet |
| `MIDDLE`, `walk/spot.rs` | `0.03` | How near the middle between its feet across the facing the body is as the standing law takes over, m (estimate, §582). | not moved yet |
| `FEET_FACING`, `walk/spot.rs` | `0.12` | How near the heading both feet and the pelvis point once the person faces it, rad (estimates, §582). | not moved yet |
| `FEET_RESTING`, `walk/spot.rs` | `0.2` | The same for a foot of a person who already stands facing that way, rad (estimate, §958): their feet can creep round by some degrees while they stand, and they don't step for that. | not moved yet |
| `PLACED`, `walk/spot.rs` | `0.04` | How near its place each foot stands once the person is there, m (estimate, §582). | not moved yet |
| `ASIDE`, `walk/spot.rs` | `0.02` | How far to a side a place lies for the foot on that side to go first, m (estimate, §958). | not moved yet |
| `APART`, `walk/spot.rs` | `0.1` | How far apart the feet may point, rad, before the one behind follows the other (estimate, §582). | not moved yet |
| `CROUCHED`, `walk/spot.rs` | `0.35` | How far off the way asked a crouched person faces before they come up to turn, rad: 20° (estimate, §1266). | not moved yet |
| `HOLD_FROM`, `walk/swing.rs` | `0.5` | The share of the swing after which the foot's placement across the heading is held (estimate, §416). | not moved yet |
| `HOLD_ALONG`, `walk/swing.rs` | `0.75` | The share of the swing after which the foot's placement along the heading is held (estimate, §428). | not moved yet |
| `NOSE_CLEAR`, `walk/swing.rs` | `0.04` | How far over a step up's level the foot is held from the toe's coming this near its nose until the heel is past it, m (estimate, `docs/decisions.md` §468). | not moved yet |
| `FARTHER`, `walk/swing.rs` | `0.1` | How far the held footfall goes on out in a turn at most, m (estimate, §1500). | not moved yet |
| `WAITS`, `walk/treads.rs` | `1.5` | The longest both feet stay down waiting for it, s (estimate, §801). | not moved yet |
| `BALL`, `walk/treads.rs` | `0.75` | Where along the toe's length the ball of the foot stands, from the ankle (estimate, §801). | not moved yet |
| `FRONT`, `walk/treads.rs` | `0.985` | The front leg's length with both feet down, over its whole length, that the rear knee keeps to (estimate, §801). | not moved yet |
| `GIVES`, `walk/treads.rs` | `[0.05, 0.02]` | How far from the leg's length as it is the rear knee is asked, m: shorter and longer (estimate, §801). | not moved yet |
| `LEAST_GIVEN`, `walk/treads.rs` | `0.08` | The least the front foot stands under the rear one for it, m (estimate, §801). | not moved yet |
| `FOLDED`, `walk/treads.rs` | `0.55` | The shortest the rear leg is asked, over its whole length (estimate, §801). | not moved yet |
| `OPEN_STEP`, `walk/turn.rs` | `0.35` | The most a step's heading turns when its foot swings on the inside of the turn, rad: 20° (estimate, `docs/decisions.md` §582). | not moved yet |
| `CROSS_STEP`, `walk/turn.rs` | `0.15` | The same when it swings on the outside, rad (estimate, §582). | not moved yet |
| `FULL_TURN_SPEED`, `walk/turn.rs` | `0.55` | The speed over which a step turns less, in proportion, m/s (estimate, §582): the push across the heading a turn takes grows with the speed. | not moved yet |
| `PELVIS_RATE`, `walk/turn.rs` | `0.7` | How fast the pelvis turns to its step's heading, rad/s (estimate, §582). | not moved yet |
| `SOLE_RATE`, `walk/turn.rs` | `3.0` | How fast a foot in the air turns, rad/s (estimate, §582). | not moved yet |
| `SHARP`, `walk/turn.rs` | `0.3` | The turn left over which a fast walk slows, rad (estimate, §582), and the speed it slows to, m/s. | not moved yet |
| `DEEP`, `walk/wade.rs` | `0.25` | The depth by which a walk is all wading, m (estimate, §637): halfway up the shin. | not moved yet |
| `SWINGS`, `walk/wade.rs` | `3.2` | The swinging leg's speed through still water over the walk's, on the mean over the swing (estimate, §637): the foot goes two steps' length in a swing of 0.5 s of the step's 0.8. | not moved yet |
| `HELD`, `walk/wade.rs` | `1.2` | The most the depth times the square of the leg's speed through the water comes to, m³/s² (estimate, §637): about 70 N on a leg 0.11 m across. | not moved yet |
| `LEAST`, `walk/wade.rs` | `0.15` | The least pace waded at, m/s: held slower than this by the water, the person stands (estimate, §637). | not moved yet |
| `LAUNCH`, `walk.rs` | `0.10` | How far past the ankles' midpoint the capture point runs before the first foot lifts, m (estimate, `docs/decisions.md` §416). | not moved yet |
| `ASTRAY`, `walk.rs` | `0.005` | How far past the ankles' midpoint it may run toward the foot about to lift before that foot lifts sooner, m, and how far ahead it has to be for that, m (estimates, §1302: tried from −0.02 to 0.02, and from nothing to 0.06). | not moved yet |
| `LAUNCH_LEAN`, `walk.rs` | `0.15` | How far ahead of the quiet-stance point the standing law aims while launching, m (estimate, §416). | not moved yet |
| `LONGEST_LAUNCH`, `walk.rs` | `1.0` | The longest a launch waits for the capture point, s (estimate, §416). | not moved yet |
| `DOUBLE`, `walk.rs` | `0.10` | The least double support's time, s: about a tenth of a step at a free walk (Perry & Burnfield 2010's 10 % of the cycle at each foot change is about 0.11 s; estimate, §416); a slower walk's is longer (its cadence's). | not moved yet |
| `NARROWEST`, `walk.rs` | `0.08` | The nearest the swing foot lands to the stance foot across the heading, m (estimate, §416). | not moved yet |
| `WIDEST`, `walk.rs` | `0.40` | The farthest, m (estimate, §416). | not moved yet |
| `SLICK`, `walk.rs` | `0.05` | How much wider a step is placed with soles wet or oily all over, m (estimate): what a sole slides in as it takes the weight. | not moved yet |
| `SHORTEST`, `walk.rs` | `0.6` | The shortest a walking step is placed, over its planned length (estimate, `docs/decisions.md` §428). | not moved yet |
| `LONGEST`, `walk.rs` | `1.4` | The longest, over its planned length (estimate, §428). | not moved yet |
| `ALONG_FROM`, `walk.rs` | `0.3` | The share of the swing from which its placement along the heading follows the capture point (estimate, §428). | not moved yet |
| `ALONG_FULL`, `walk.rs` | `0.5` | The share from which it follows it at [`ALONG_GAIN`] (estimate, §428). | not moved yet |
| `ALONG_GAIN`, `walk.rs` | `0.7` | The share of the capture point's call on the step's length that is taken (estimate, §428). | not moved yet |
| `STEEPEST_SHORTENED`, `walk.rs` | `0.25` | The steepest rise the shortening follows (estimate, §428). | not moved yet |
| `BESIDE`, `walk.rs` | `0.3` | How far to each side of the body the ground is read for the foot to set off with, m, and the rise over its run from which one side counts as uphill (estimates, §1221). | not moved yet |
| `AHEAD`, `walk.rs` | `0.6` | How far ahead the slope is read for it, m (estimate, §960). | not moved yet |
| `DOWN`, `walk.rs` | `0.55` | The height of the centre of mass under which a walker has fallen, over its standing height (estimate, §960). | not moved yet |
| `TIPPED`, `walk.rs` | `0.64` | The cosine of the trunk's tilt past which one has, 50° (estimate, §960). | not moved yet |
| `TAKES_OVER`, `walk.rs` | `(0.6, 1.2)` | The slowest and fastest first step of a walk that takes over from a run, m/s (an estimate). | not moved yet |
| `SLOWER`, `walk.rs` | `0.7` | The share of its last pace at which a walk that is stopping takes a step more (an estimate). | not moved yet |
| `AFLOAT`, `water.rs` | `0.5` | The gravity left under which water carries the body, over the whole (estimate, §962). | not moved yet |
| `LEAST_GRAVITY`, `water.rs` | `0.1` | The least gravity counted on by one the water all but carries, over the whole (estimate, §960). | not moved yet |
| `JACKET_HIGH`, `water.rs` | `0.25` | How far above the torso's centre the jacket's lift acts, over the torso's length: the upper chest (estimate, `docs/decisions.md` §364). | not moved yet |
| `JACKET_DEPTH`, `water.rs` | `0.10` | The jacket's depth of foam, m: its lift goes from none to full as its centre sinks through this (estimate, §364). | not moved yet |
| `CLOSES`, `wield.rs` | `0.04` | How near its place on the shaft a hand closes, m, and its grasp at most, N along each axis (estimates). | not moved yet |
| `STIFF`, `wield.rs` | `700.0` | How a hand's pull grows with how far it is behind, N/m, with how much slower it goes, N·s/m, and with how long, 1/s; and its most, N (estimates). | not moved yet |
| `HELD`, `wield.rs` | `120.0` | The most of it that has grown so: more would fling the tool as whatever held it lets go, N (an estimate). | not moved yet |
| `LETS_GO`, `wield.rs` | `0.1` | How soon they let go of it once the tool is past its mark, s (an estimate: a quick correction's time). | not moved yet |
| `RUNS`, `wield.rs` | `0.3` | And how much faster than they mean it goes for them to let go of it as soon as that, m/s (an estimate). | not moved yet |
| `TWIST`, `wield.rs` | `15.0` | What two hands turn a shaft with, N·m, and how fast they close on it, 1/s (estimates). | not moved yet |
| `LAGS`, `wind.rs` | `0.3` | How long a person takes to lean into a wind that has changed, s (an estimate: a sway or two). | not moved yet |
| `SLOWS`, `wind.rs` | `2.5` | How much slower a person walks into a wind, over the lean it asks, and the least share of the pace that is left (estimates, §1291: tried between 2 and 4.5; at their own pace all fell against 15 m/s, with 2.5 none does against 17.5). | not moved yet |

- `airbag.rs`: 3: velocity-change sensing with a bias; the figures are estimates that fire within some 15 ms at 50 km/h into a wall and never in a 10 km/h bump). - **The bag** ([`Airbag`]) is a chamber with a fixed supply of hot nitrogen let in over 35 ms, two vents at its back, and the volume its occupant leaves it.
- `ground.rs`: The steps are 0.7 m (estimate, §379).
- `reduced.rs`: The reduced physical body, LOD1 (`person-body-balance.md` §5): one upright rigid body with the person's whole mass and its inertia about the centre of mass, standing on the ground by contact, walked by a horizontal drive and held upright by the balance's wrench. - **The body.** A capsule standing upright, its centre at the standing body's centre of mass (the layout's), its foot on the ground; its mass the build's …
- `soles.rs`: It carries that onto the next floor and leaves some of it there with every footfall: a quarter of the water, so that a track of wet prints fades over a dozen steps, and a tenth of the oil (estimates).

## kn-couple-rigging

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `WEAKENS`, `cable.rs` | `4.0` | How steeply it weakens as its bends run out: a tenth gone at three fifths of them, where its broken wires would have it taken off (an estimate). | more: `cable::tests::a_parted_rope_whips_back`; less: `cable::tests::a_parted_rope_whips_back` |
| `PROOFED`, `gear.rs` | `0.01` | How much wider a grade 8 hook's throat stays after its proof load of 2.5 times its limit, and as it breaks at 4 times (EN 1677-1 asks that it keep its shape at the one and bend well before the other; the shares are estimates). | more: `gear::tests::gear_loses_by_how_it_is_used`; less: `gear::tests::gear_loses_by_how_it_is_used` |
| `LATCH`, `gear.rs` | `0.10` | How far a throat opens before its latch no longer reaches its tip (an estimate from its overlap). | more: `gear::tests::gear_loses_by_how_it_is_used` |
| `OVER_D`, `grade.rs` | `3.5` | The static strength of a coupling's steel over its `D` value. An estimate: the 2-inch kingpin of a fifth wheel of class G50, `D` = 150 kN (UN Regulation 55, Annex 5), shears through its 50.8 mm neck, 2,027 mm² of steel at 700 MPa in tension and 0.6 of that in shear, at 851 kN, 5.7 `D`; bent by the plate's height above it, it goes at some two thirds of that. | none |
| `SLACK`, `overrun.rs` | `0.02` | The head's travel to the shoes' touch, and from there to that push, m (typical of a 100 mm stroke; estimates). | none |
| `CARRIED`, `overrun.rs` | `0.5` | How far a drum turns backward before its leading shoe has been carried off (an estimate). | none |

- `grade.rs`: What the rules test fixes the locks' strengths here; no rule gives the force at which the steel round the lock breaks, only the ±0.6 `D` it must bear two million times over (Annex 6), so [`OVER_D`] is an estimate.
- `grade.rs`: A tow bar and an A-frame, bent (an estimate: 10 kN bends the pair some 2 mm).
- `grade.rs`: Two frames bending and the plate's rubber bushes (an estimate).
- `grade.rs`: A lifting hook of working load limit `wll`: its bowl bears four times it, and its spring latch only keeps a slack ring from falling out (EN 1677-2 has it hold the ring in, not the load; the twentieth here is an estimate).
- `grade.rs`: A sling's wire gives far more than the hook does (an estimate for a short one).
- `lashing.rs`: Sawn through by 150 J on a cut plate's edge (an estimate).
- `winding.rs`: **Estimates:** the tenth, and what a crushed turn and a kink cost the rope.

## kn-couple-sensors

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `SETTLES`, `satellite.rs` | `20.0` | How long a carrier fix takes to settle, s, once corrections and satellites are there (tens of seconds; an estimate). | more: `tests::a_receiver_is_as_good_as_its_class_and_lost_under_a_roof` |
| `LEANS`, `spun.rs` | `0.5 * DEGREE_A_MINUTE` | What its own lack of balance turns it by, and the rub of the gimbals' bearings, at full speed (**estimates**). | none |

## kn-couple-terrain

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `ASIDE`, `boulders/broken.rs` | `0.1` | How far from its middle a stone splits at the most, as a share of its longest side: rock has its own seams (an estimate). | none |
| `RUBS`, `leg.rs` | `700.0` | What a strut's oil or a spring's leaves rub with as the leg swings, N·m·s/rad (an estimate: a fifth of critical). | less: `leg::tests::a_leg_goes_over_a_stone_at_its_release_and_sets_itself_again` |
| `FIRM`, `leg.rs` | `[5.8e6, 5.0e3]` | What a bolt in its holes gives, N·m/rad, and its damping, N·m·s/rad (estimates: | none |
| `BREAKS`, `shovel/blade.rs` | `0.05` | How far soil is pushed for its whole passive push, over how deep it is: Twice as far on, its cohesion is gone (an estimate). | none |
| `NOSE`, `teeth.rs` | `Meters::new(0.04)` | The radius of the nose an adapter shows with its tooth gone, m (an estimate of a 20 t excavator's). | none |
| `BUILDS`, `tine/board.rs` | `1.0` | How far a plough goes while soil builds up on its board by e, or comes off it, m (an estimate: about the board's own length). | more: `tine::tests::a_plough_that_does_not_scour_pushes_its_slice_along`, `tine::tests::a_rusty_board_scours_when_the_slice_has_rubbed_it_bright`; less: `tine::tests::a_plough_that_does_not_scour_pushes_its_slice_along` |
| `RUBS_OFF`, `tine/board.rs` | `2.0e5` | The rubbing by quartz that takes rust off by e, J/m² (an estimate: half a kilometre of sand). | more: `tine::tests::a_rusty_board_scours_when_the_slice_has_rubbed_it_bright`; less: `tine::tests::a_rusty_board_scours_when_the_slice_has_rubbed_it_bright` |

- `boulders/aboard.rs`: A stone no longer than a third of the bucket's lip goes in with the soil: excavators are chosen so that their bucket is some three times as wide as the largest stone to be dug (an estimate from practice), and past that one jams across it or is shoved ahead.
- `footing.rs`: 3), the ground's slope read as its mean fall to the lowest of four places a footing's breadth away (estimate).

## kn-couple-traction

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `CONTROLLER`, `brake_rows/lead.rs` | `0.03` | The controller's own resistance, Ω, and the breakaway battery's, with what it holds, A·h (the catalogue's 5; its resistance an estimate). | none |
| `COVERS`, `rail_rows/heads.rs` | `1.1e-3` | The grease that covers a stretch of gauge face as long as a cell of `Heads`, kg: a film of 20 µm, 30 mm high, 2 m long, at 900 kg/m³ (estimates). | none |
| `UNDER`, `rail_rows/hotbox.rs` | `0.2` | How far under its middle a box ends, m (an estimate: a 130 mm journal's bearing of 0.24 m in its housing). | none |
| `LEAD`, `rail_rows/points.rs` | `0.53e-3` | The bar's travel for each radian of its motor's turn, m, and the share of the motor's work its gears and screw pass on (an estimate). | more: `rail_rows::tests::points::a_point_machine_throws_its_switch_and_proves_it` |
| `TURNS`, `rail_rows/points.rs` | `0.004` | The motor's and its gears' moment of inertia at its shaft, kg m² (an estimate for some 700 W). | none |
| `STEEL`, `suspension_rows/boxed.rs` | `(1.0e5, 1.0e4)` | What damps its horn and its coils' own steel, N·s/m, along and across: an estimate of a few hundredths of critical. | none |
| `CLEAR`, `suspension_rows/boxed.rs` | `0.15` | How far past its springs' solid height a frame comes down on a wheelset whose journal has broken off in the box, m: the box's housing, its bearing in it, no longer stands between them (an estimate from a 0.3 m box's size). | not moved yet |
| `DAMPED`, `suspension_rows/rolled.rs` | `0.05` | The share of critical its own steel and its rubbers damp a bar or a rod by: an estimate. | not moved yet |
| `DAMPED`, `suspension_rows/steering.rs` | `0.1` | The share of critical the torsion bar's row damps the column's turning on it by: its valve's or its motor's, an estimate. | not moved yet |
| `LEADS`, `suspension_rows/steering.rs` | `1.0 / 120.0` | How far ahead a helper leads the bar's twist, s: a motor's program answers how fast its sensor turns as well as how far, and a pump's oil squeezes through restrictors set for the same. Without it either rings its rack on the bar: an estimate, two of the world's steps at 240 Hz. | not moved yet |
| `NEXT`, `suspension_rows/tired.rs` | `0.8` | Where the next of a stack's leaves, or the next turn of a broken coil, stands as one breaks, of its own life: they were in one batch and on one road, but no two last alike. An estimate. | not moved yet |
| `DRIES`, `tyre_rows/ground/clods.rs` | `0.35` | How full of water mud is that has dried, and that sticks to a tyre, of its pores; and the water on it that makes it as slick, m (the first and the last are estimates). | not moved yet |
| `WALL_DAMPING`, `tyre_rows/ground/press.rs` | `0.1` | The damping of a tyre squeezed on a wall, over critical for the mass its push would carry: an estimate, for its rubber's own loss and its tread's rubbing on the wall. | not moved yet |
| `BULGE`, `tyre_rows/ground/press.rs` | `0.1` | How far a tyre's sidewall bulges past its rim, over its width: an estimate. | not moved yet |
| `GLAZES`, `tyre_rows/ground/snow.rs` | `80e3` | The friction's work that polishes `1 − 1/e` of packed snow to ice, J/m²: An estimate, with this to check it: where cars without studs had driven, braked and set off 642 times on a test track at 0 °C, its packed snow held 22 to 23 % less than where all had studs (M. | not moved yet |
| `CUTS`, `tyre_rows/rim.rs` | `294.0` | The work that cuts a pinched tyre, J, and the slits it leaves, m²: two of 60 mm by half a millimetre (an estimate). | not moved yet |

- `brake_rows/magnet.rs`: Its face, lever and slack are estimates that brake that axle at half its weight on 12 V, as a trailer's must.
- `tyre_rows/rim.rs`: The force that energy raises on the bottomed rim's stiffness is what a wheel must take whole, `√(2 E K)`; it is taken to start bending at half of it (an estimate): 39 kN for a car wheel of 615 kg.

## kn-couple-weather

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `CONTRAST`, `beam.rs` | `0.12` | The contrast that a driver's eye needs over the veil, two and a half times Koschmieder's twentieth, which is for someone who knows where to look; and the least it picks out in the dark, cd/m² (estimates). | none |
| `ARM`, `bonnet.rs` | `(130.0, 0.7, 5.0)` | The strongest a hand lifts at its edge, N, how fast it goes, m/s, and how long it goes on before giving up, s (estimates: an arm raised to the shoulder). | less: `bonnet::tests::snow_and_wind_count` |
| `DROP`, `cab/mist.rs` | `30e-6` | A fine mist's drops, m: an estimate; and water's density, kg/m³. | none |
| `DRIFTED`, `drift.rs` | `KilogramsPerCubicMeter::new(250.0)` | The density new drifts lie at: wind-broken grains pack closer than flakes do, about this (an estimate). | more: `drift::tests::a_slanting_wind_fills_it_too`; less: `drift::tests::a_slanting_wind_fills_it_too` |
| `LORRY`, `fabric.rs` | `Self { weight: 0.68, stiff: 40e3, bears: 57e3, tears: 300.0 }` | PVC on polyester, 680 g/m², half a millimetre thick. Its stiffness is an **estimate**: such cloths' threads straighten first, and an eighth of their pull at parting stretches it by a sixth. | more: `fabric::tests::a_strip_bellies_as_a_membrane_does`, `tarp::tests::an_old_sheet_goes_at_thirty`; less: `fabric::tests::a_strip_bellies_as_a_membrane_does`, `tarp::tests::a_loose_side_beats`, `tarp::tests::an_old_sheet_goes_at_thirty` |
| `GLASS`, `heated.rs` | `1.2` | Its glass, m², and what it draws whole at twelve volts, A (a car's; the makers give 60 to 80 A), with its lead's resistance, Ω, and how long its relay holds, s (**estimates**). | none |
| `FILAMENT`, `lens.rs` | `0.5` | The share of a filament lamp's power that its lens takes in, and of a diode lamp's: estimates. | more: `lens::tests::a_filament_keeps_its_lens_warm_and_a_diode_does_not`; less: `front::tests::snow_dims_a_diode_lamp_and_not_a_filament`, `lens::tests::snow_and_glaze_cover_a_cold_lens` |
| `HEAD`, `rail.rs` | `Road { texture: Meters::new(2e-5), drain_length: Meters::new(0.035), slope: 0.06 }` | A rail head as a surface that drains: a crown 70 mm wide shedding to both sides over 35 mm, at the slope its 300 mm radius has half way down. Dew and the last of the rain cling to it as beads that do not run, 10 to 20 µm of water (an estimate: beads a tenth of a millimetre high over a fifth of it), as water stays in a road's texture. | none |
| `LOW`, `rail.rs` | `0.452` | The wind at a rail, of what blows 2 m up: a rail stands 0.2 m over its ballast's stones, whose roughness is some 0.03 m, `ln(0.2 / 0.03) / ln(2 / 0.03)` by the logarithmic wind over them (the roughness is an estimate from stones of 50 mm). | none |
| `STILL`, `screen.rs` | `7.7` | The film inside a still cab, W/(m²·K) (ISO 6946's 7.7 for a wall's inside), and with a demister blowing on it, an estimate for its slot's jet. | more: `lens::tests::snow_and_glaze_cover_a_cold_lens` |
| `BEADS`, `screen.rs` | `0.1` | The most water beads hold on clean glass before they run, kg/m²: an estimate, a tenth of a millimetre. | more: `heated::tests::a_crack_leaves_a_white_strip`, `heated::tests::it_clears_the_nights_frost_in_minutes` |
| `SWEEPS`, `screen.rs` | `KilogramsPerSquareMeter::new(1.0)` | What a blade can still sweep off, kg/m²: about a centimetre of fresh snow. The figure is an estimate, from what a blade's own spring force can push. | none |
| `BEARS`, `window.rs` | `Amps::new(13.0)` | The motor's thermal cut-out: the current it bears for good, how slowly it warms and cools, s, and how far it cools before it closes again (estimates: some 8 s stalled and 20 s to close, as makers of lift motors with one give). | less: `window::tests::it_shuts_stalls_and_stays` |
| `STRETCH`, `window.rs` | `5e4` | The cable's stretch with its brackets and guides, N/m (an estimate: | none |
| `STIFFENS`, `window.rs` | `0.03` | How much more the channels drag for each kelvin under 20 °C, and their share of the dry drag where a film of water lies on the glass: estimates. | none |
| `LIP`, `wiper.rs` | `5e-3` | How wide the rubber's lip lies on the glass, m, and the shear strength of ice on rubber, Pa: an estimate, a tenth of its strength on metal (L. | none |
| `GIVES`, `wiper.rs` | `0.1` | How far the linkage gives before the blades must move, rad at the blade: an estimate, six degrees. | none |
| `NEW`, `wiper.rs` | `0.003` | What a new blade leaves of the water, and a worn-out one, kg/m²: estimates. | none |

- `cab.rs`: The sun through its glass falls on them too ([`Cab::sunned`]). [`CabSpec::PICKUP`]'s sizes are an ordinary double cab's and its inside films ISO 6946:2017's still-air ones: estimates.
- `fabric.rs`: The same after `years` in the sun: a sixth of its strength goes each year at first (an estimate).
- `filter.rs`: 5 m² of 110 g/m² paper that holds its own weight of water; a box that takes 0.5 kg of snow and drains four fifths of the water before the paper (estimates).
- `filter.rs`: A tractor's or a loader's, dry: a capped stack over the bonnet with none of its mouth to the front and a spinner that throws out nine tenths of the water, over 9 m² of paper (estimates).
- `laden.rs`: Air at `air` streams past it at `past` for `dt`: dry snow that has not settled hard blows off its far edge, as wind takes snow along the ground (estimate).
- `overhead.rs`: 14), and its sag is `w L² / (8 H)`. - **It parts** where the tension passes the conductor's rated strength less what the span's joints and years have taken off it, a share of up to a fifth that is each span's own (an estimate).
- `pole.rs`: The pole bends towards them, which slackens them, to where its own stiffness, that of a tapered cantilever `3π E d³ d_t / (64 h³)`, holds what is left of the pull; the sudden change throws it half as far again (an estimate).
- `pole.rs`: One heavy with ice pulls on, the pole falls and lets the next span go slack, and pole after pole goes down until a stayed one: the cascade that takes whole lines down in ice storms. - **Rot** at the ground line leaves less wood: each pole's own depth, most of them sound and a few bad (an estimate).
- `tarp.rs`: The eddies go down the box at six tenths of the wind's speed and are what makes the sheet ripple and snatch at its ropes (a fifth of the wind's speed over the box's height of them a second, Strouhal's; their size is an **estimate**). - **Off the load,** a part of the sheet that has come loose is a flag: the wind takes it by the face it shows, against its own motion. - **The ropes** pull at eyelets in its hem.
- `tarp.rs`: An eyelet pulls out at some 900 N of a new sheet (an **estimate**), and leaves a cut: from there a third of that tears the cloth on.
- `wiper.rs`: These are estimates: the way friction goes with the water is G.
- `wiper.rs`: On dry glass it drags five times as hard and has no water to carry off the heat, and a stroke there takes as much of it as [`SCRAPES`] wet ones, on ice or grit more (estimates). - **What it clears.** Each stroke takes the water and the loose snow off the glass; a worn blade leaves more.
- `wiper.rs`: `dt` in air at `air`: a tank of a few litres comes to it over about an hour (an estimate).

## kn-crop

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `KNITTED`, `bale.rs` | `Self { breaks: NewtonsPerMeter::new(379.0 / (7.0 * 0.0254)), stretches: 0.209, braked: …` | A DLG tested net: Its brake's stretch is an estimate. | more: `bale::tests::a_bale_springs_out_until_its_net_holds_it_and_rolls_on_a_hill`; less: `bale::tests::a_bale_springs_out_until_its_net_holds_it_and_rolls_on_a_hill` |
| `RELAXES`, `bale.rs` | `0.16` | How much of what it pressed its rollers with the bale still pushes out with once the crop has relaxed: alfalfa's stress in a baler fell to 3 to 6 kPa (Fang et al., *BioResources* 14(2):3860, 2019). And how far it springs out, over its radius, when nothing holds it (an estimate). | more: `bale::tests::a_bale_springs_out_until_its_net_holds_it_and_rolls_on_a_hill`; less: `bale::tests::a_bale_springs_out_until_its_net_holds_it_and_rolls_on_a_hill` |
| `LOSES`, `bale.rs` | `0.3` | The share of the work of flattening a bale's foot that it does not give back as it rolls on (an estimate for dry crop). | none |
| `FEEDS`, `chamber.rs` | `4.0e3` | Feeding, W: 10 t/h at the 0.4 kWh/t left for pick-up and rotor (an estimate). | more: `chamber::tests::a_bale_takes_a_tenth_of_its_last_power_at_half_its_mass_and_the_measured_mean`; less: `chamber::tests::a_bale_takes_a_tenth_of_its_last_power_at_half_its_mass_and_the_measured_mean` |
| `HAY`, `crop.rs` | `Self { at_one: KilogramsPerCubicMeter::new(75.9), power: 0.24, friction: 0.3 }` | Alfalfa hay at some 20 % moisture: Its friction on steel is an estimate inside the 0.2 to 0.4 usual for dry forage. | more: `chamber::tests::a_bale_takes_a_tenth_of_its_last_power_at_half_its_mass_and_the_measured_mean`; less: `chamber::tests::a_bale_takes_a_tenth_of_its_last_power_at_half_its_mass_and_the_measured_mean` |
| `STUBBLE`, `feed.rs` | `0.05` | How far the stubble holds a swath off the ground: mown at some 7 cm, the swath's weight lays the lowest of it a little under that (an estimate). | none |

## kn-drivetrain

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `GRIPS`, `belt.rs` | `(1.0, 0.45)` | Sixty degrees' rubber ribs' friction with the grip of 40° grooves, dry, new and glazed, and what is left of it wet (estimates; | more: `belt::tests::a_slack_belt_burns_itself_out_and_a_wet_one_dries`, `belt::tests::it_slips_where_euler_and_eytelwein_say`; less: `belt::tests::it_slips_where_euler_and_eytelwein_say` |
| `DRIES`, `belt.rs` | `45.0` | How long it runs until it is dry again, s (estimate). | none |
| `HEAT`, `belt.rs` | `(280.0, 18.0)` | A belt's heat capacity a metre, J/(m·K), and what the air and the pulleys take from it a metre, W/(m·K), for a six-ribbed one (estimates). | none |
| `LASTS`, `belt.rs` | `3e7` | The slip's work that wears a metre of it out at that reference, J/m (estimate: a very slack one lasts a day or two of work). | none |
| `RUBS`, `cable.rs` | `[0.08, 0.28]` | The friction of wire in a lined conduit, new, and in a rusted one; and what binds it, N a metre, new and rusted (estimates; makers give a lined cable 80 to 90 % through 90°, and sheaths catalogued without a liner half of that). | more: `cable::tests::it_passes_what_its_bends_leave`; less: `cable::tests::it_passes_what_its_bends_leave` |
| `ICE`, `cable.rs` | `480.0` | What ice in it holds, N a metre (estimate: a wire frozen over some of its length). | more: `cable::tests::ice_locks_it_and_a_frayed_one_parts` |
| `BRAKE`, `cable.rs` | `Self { length: Meters::new(1.4), bends: 3.5, stiffness: Newtons::new(1.75e5), strength: …` | A motorcycle's or a hand brake's: 1.9 mm of strand, 1.4 m round some 200° of bends (estimates of the class). | more: `cable::tests::ice_locks_it_and_a_frayed_one_parts`, `cable::tests::it_passes_what_its_bends_leave`; less: `cable::tests::it_passes_what_its_bends_leave` |
| `WEARS`, `chain.rs` | `(1.64e-16, 100.0)` | The wear of an oiled pin, m²/N, and how much faster a dry one goes (estimate: makers state a hundredth to a third of the life without oil). | more: `chain::tests::it_lasts_what_it_is_rated_for`; less: `chain::tests::it_lasts_what_it_is_rated_for` |
| `GIVES`, `chain.rs` | `(0.03, 1e-4)` | How far a strand stretches at its breaking load, and its damping's time, s (estimates of the class). | none |
| `TRUCK`, `clutch/servo.rs` | `Self { pedal: 6.0, master: SquareMeters::new(4.0e-4), oil: SquareMeters::new(6.2e-4), …` | A heavy truck's: 100 mm of air over 28 mm of oil (estimates of the class). | more: `clutch::servo::tests::air_takes_most_of_the_spring`; less: `clutch::servo::tests::air_takes_most_of_the_spring` |
| `FED`, `clutch/wet.rs` | `2.5e-4` | What an open pack is fed, m³/s for each m² of its faces: 0.2 L/min for a gap of 140 cm² (estimate; a box gives its open packs less than those that slip), and its oil's density, kg/m³. | more: `clutch::wet::tests::an_open_pack_flings_its_oil_out`; less: `clutch::wet::tests::an_open_pack_flings_its_oil_out` |
| `CREEPS`, `gearbox/cvt.rs` | `0.03` | The slide past which a belt's elements weld, a share of the pulley's speed; the severe wear, `K / H`, m²/N (`K` 2e-4 on 7 GPa, an **estimate** from Rabinowicz's table for like metals, poorly oiled); the depth that spoils a face and the share of its friction that is then gone. | none |
| `CHIPS`, `leg.rs` | `0.05` | The share of a knock's energy that chips the corners (estimate: the rest rings in the gears). | more: `leg::tests::it_goes_into_gear_at_an_idle_and_grinds_at_speed`; less: `leg::tests::it_goes_into_gear_at_an_idle_and_grinds_at_speed` |
| `GRIPS`, `variator.rs` | `(0.35, 0.16)` | Rubber's friction on a sheave, new, glazed, and what of it is left wet; and the share of it that holds the belt from sliding in as it stands (estimates). | more: `variator::tests::it_shifts_by_speed_and_backs_off_under_load`; less: `variator::tests::it_slips_with_a_tired_spring_or_wet` |
| `SHIFTS`, `variator.rs` | `1.6e-4` | How far it moves out a radian of the driver's turning with nothing against it, m (estimate: full throttle shifts one down in half a second). | none |
| `HEAT`, `variator.rs` | `(260.0, 4.5)` | Its heat's share: what it holds, J/K, and what the case's draught takes, W/K; where its skin glazes, °C, and how long that takes, s (estimates). | none |
| `SCOOTER`, `variator.rs` | `Self { centres: Meters::new(0.285), length: Meters::new(0.8163), front: …` | A 150 cm³ scooter's: a belt 20 mm wide and 0.82 m long, 11 g rollers (estimates of the class). | more: `variator::tests::its_shoes_take_hold_with_speed`; less: `variator::tests::its_shoes_take_hold_with_speed` |
| `SCOOTER`, `variator.rs` | `Self { mass: Kilograms::new(0.50), radii: [Meters::new(0.045), Meters::new(0.0625)], …` | A 150 cm³ scooter's (estimates of the class). | more: `variator::tests::its_shoes_take_hold_with_speed`; less: `variator::tests::its_shoes_take_hold_with_speed` |

- `bath/dry.rs`: How long a film clings, how fast teeth scuff, where the rollers weld and the conductances are **estimates**.
- `clutch/diaphragm.rs`: The plate presses on the disc through the waved springs between its facings, `F = F₁ (c / c₁)²` (**estimate**: the curve every maker shapes; squared, it starts soft and ends hard).
- `gearbox/cvt.rs`: The input pulley's pitch radius follows the ratio with the two radii's sum held, `r_in = S / (1 + i)`, which is the belt's length to first order (an **estimate** of the geometry: the exact length adds the wrap's change, `docs/decisions.md` §212).
- `gearbox/tooth.rs`: That their number grows with the share of the life gone, and that what they take is width, is an **estimate** in keeping with that measure.

## kn-dust

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `SPRAY`, `cloud.rs` | `Self { wide: Meters::new(150e-6), density: KilogramsPerCubicMeter::new(1_000.0), falls: …` | Spray torn off water: drops of 150 µm, at a drag for spheres' 0.5 m/s (an estimate of what hangs, not of what falls straight back). | none |

## kn-electric-machine


- `synchronous/protection/bounds.rs`: The bounds are estimates outside ISO 8528-5's class G2 (a load step may take the frequency to −10 % and +12 % and the voltage to −20 % and +25 % for a few seconds), at the times IEEE Std C37.102 gives.
- `synchronous/protection.rs`: The settings are per unit of the machine's own rating, and estimates in the ranges the guide gives.

## kn-engine

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `FLAP`, `air/blower.rs` | `2e4` | The vacuum in the manifold that has its flap wide open, Pa (this crate's estimate of an actuator's spring). | none |
| `DUCT`, `air/path.rs` | `0.02` | How long the duct between the air filter and the engine evens the flow through the filter out over, s (an estimate: a few litres of air at a kilopascal or two of the filter's drag). | less: `engine::faults::a_clogged_filter_a_starved_rail_and_oil_in_the_air` |
| `SUCKS`, `air/path.rs` | `4e3` | How far under its mean an exhaust manifold's pressure falls between the pulses, on the mean over a cycle, Pa (estimate: pulses of 0.2 to 0.4 bar at the ports). | none |
| `PIPE`, `air/runners/trace.rs` | `(0.03, 0.4)` | The runner's friction factor and its mouth's loss with a bell on it, and the port's bends (estimates). | less: `air::runners::tests::a_pipe_is_tuned_to_engelmans_speed` |
| `RIM`, `engine/boost.rs` | `(520.0, 20.0)` | The rim speed its controller lets a compressor wheel reach, and the speed over it that opens fully, m/s: a sixth under what a cast wheel bursts at (an estimate). | less: `engine::c9::eng_01_its_fuel_goes_where_a_real_engines_goes`, `engine::genset::mech_06_the_genset_takes_its_block_loads_inside_iso_8528_5`, `engine::genset::mech_06_the_wastegate_holds_its_limit_at_rated_without_a_cycle` |
| `SPOT`, `engine/condition.rs` | `1.2` | How far the deck between a cylinder's valves stands over the water beside the mean of all its walls, crown and valves among them, which is what the engine keeps (estimate: it puts a petrol engine's deck at 280 °C at rated speed and full load, a diesel's at 170). | none |
| `GRIPS`, `engine/condition.rs` | `[40.0, 100.0]` | How far past aluminium's limit the hottest spot stands when the piston, which is of it in either kind of engine, starts to grip its bore, and is fast in it, K (estimates). | none |
| `WARP`, `engine/condition.rs` | `2.7e3` | The kelvin-seconds past that open the gasket by [`OPENED`] (estimate: | none |
| `FLOAT`, `engine/condition.rs` | `[15.0, 23.0]` | The mean piston speeds at which valves float, diesel and spark engines, m/s (estimates: a third past the usual rated 11.5 and 17 m/s of Heywood's table 2.1). | more: `engine::faults::over_revved_valves_float_and_then_bend`; less: `engine::breath::tests::a_moving_cam_fills_the_torque_curve_at_both_ends`, `engine::faults::over_revved_valves_float_and_then_bend` |
| `LATE`, `engine/condition.rs` | `2.5` | The charge lost for each part of the float speed past it (estimate). | none |
| `MEET`, `engine/condition.rs` | `0.25` | How far past the float speed the valves meet the pistons, parts of it (estimate). | more: `engine::faults::over_revved_valves_float_and_then_bend` |
| `LANDS`, `engine/condition.rs` | `2_000.0` | The knocking cycles at an intensity of one past [`HARMLESS`] that break the ring lands (estimate: a minute of a four-stroke at 4,000 rpm). | none |
| `BROKEN`, `engine/condition.rs` | `12.0` | The rings' gap once their lands are broken, over a new one's (estimate). | less: `engine::faults::heavy_knock_breaks_the_ring_lands` |
| `DRIBBLE`, `engine/fuel.rs` | `[0.6, 0.15, 6.0]` | What a dribbling injector does where a good one's spray does nothing: its burn longer by this part, this share of its fuel left unburnt, and this many times more soot on top (estimates). | none |
| `LIQUID`, `engine/fuel.rs` | `2100.0` | Liquid diesel's specific heat, J/(kg·K) (about 2.1 kJ/(kg·K)), and the mid-boiling point it is heated to, K (T50 of about 270 °C): the spray's sensible heating from the tank's temperature (an estimate of the whole spray evaporating into the charge it ignites in). | none |
| `DAMP`, `engine/lighting.rs` | `5e-6` | What a wholly wet lead lets away, S, and how long it takes to dry off a warm engine, s (estimates). | more: `engine::lit::a_spark_jumps_when_there_is_more_than_it_needs`; less: `engine::lit::a_spark_jumps_when_there_is_more_than_it_needs` |
| `NOSE`, `engine/lighting.rs` | `[150.0, 1.5e-3]` | How far a plug's nose stands over its walls at no heat, K, and by how much for each W/m² across them (estimates: they put a touring car's plug near 350 °C at idle and 770 at full power, inside every maker's 450 to 850 for work). | more: `engine::lit::a_plug_fouls_at_idle_and_cleans_itself_at_work` |
| `SOOT`, `engine/lighting.rs` | `5.5e-9` | The soot a cold nose takes on, S a second for each part of fuel too much (estimate: a carburettor's rich mixture leaves a plug at a megohm in some twenty minutes' idling). | none |
| `SETTLES`, `engine/resting.rs` | `0.6` | The pressure at the bottom of the stroke that what is shut in settles to, over the crankcase's: what the rings let out while it is squeezed they let back in while it is not, and it is squeezed the harder (estimate: it peaks at some 10 bar). | none |
| `SHUT`, `engine/step.rs` | `0.03` | The share of its charge an engine still gets past the shut flap in its intake (estimate). | none |
| `LEAK_DOWN`, `engine/step.rs` | `0.5` | The time constant of a cylinder's leak-down at rest, s (an estimate: a warm engine's compression leaks away over about a second). | none |
| `GUIDES`, `engine/step.rs` | `4e-6` | The oil a cylinder's valve guides pass on a bar of vacuum for each new set's leak past a new set, kg/s (estimate: seals worn to ten times theirs in every cylinder of a four cost it half a litre in an hour on the overrun). | more: `engine::wet::worn_stem_seals_smoke_on_the_overrun`; less: `engine::wet::worn_stem_seals_smoke_on_the_overrun` |
| `UNBURNT`, `engine/step.rs` | `0.1` | The share of its unburnt fuel that is heavy enough to settle beside its soot; the rest is carbon monoxide and light gas (estimate). | none |
| `FLOOR`, `engine/step.rs` | `(2.9e-3, 0.4)` | The least viscosity a warm engine's bearings are given, Pa·s, and the share of it their film is gone at: SAE J300's floor for its 40 grades under a bearing's own heat and shear, 2.9 mPa·s at 150 °C, and an estimate. | none |
| `MILKY`, `engine/step.rs` | `0.15` | The water in the oil that leaves no film, since the drops flash to steam where it is thinnest (estimate). | none |
| `DRIBBLES`, `engine/step.rs` | `0.03` | The share of its fuel that a wholly worn injector, and an unlit petrol cylinder, wash into the sump (estimates). | none |
| `BUILT`, `engine/water.rs` | `540e5` | The gas pressure a rod's buckling load is built for, Pa: three times a hard-worked diesel's 180 bar (estimate). | more: `engine::wet::water_met_at_speed_bends_the_rod`; less: `engine::wet::water_met_at_speed_bends_the_rod` |
| `SPRINGS`, `engine/water.rs` | `3e-3` | What a rod shortens by, elastically, as it comes to that load, over its length (estimate: | more: `engine::wet::water_met_at_speed_bends_the_rod`; less: `engine::wet::water_met_at_speed_bends_the_rod` |
| `LIGHTS`, `engine/water.rs` | `12.0` | The least compression ratio at which a diesel still lights its fuel warm (estimate). | none |
| `NARROWS`, `exhaust/cap.rs` | `0.6` | A sharp edge's contraction, and the slit a shut flap still leaves, as a share of the mouth: it hangs loose, some 5 mm off a 100 mm rim (estimate). | more: `exhaust::mouth::tests::a_rain_cap_stands_in_the_jet_and_chatters_at_idle`; less: `exhaust::mouth::tests::a_rain_cap_stands_in_the_jet_and_chatters_at_idle` |
| `BOUNCE`, `exhaust/cap.rs` | `0.2` | How much of its speed it keeps off the rim (estimate: a steel flap on a pipe's edge). | less: `exhaust::mouth::tests::a_rain_cap_stands_in_the_jet_and_chatters_at_idle` |
| `PIN`, `exhaust/cap.rs` | `(0.3, 0.003, 0.5)` | Its hinge: rusty steel's friction on a pin of this radius, m, and the rate below which the pin creeps, rad/s (estimates). | none |
| `LASTS`, `exhaust/three_way.rs` | `100.0` | The hours at that heat that age one out (estimate). | none |
| `EVENS`, `exhaust/three_way.rs` | `0.1` | How long its passages take to even the cylinders' pulses out, s (estimate). | none |
| `REFERENCE_BORE`, `friction/chen_flynn.rs` | `0.085` | The bore Chen–Flynn's unscaled coefficients stand for, m (an estimate: a passenger-car or light-truck bore). | more: `engine::scaling::eng_01_efficiency_rises_with_bore_from_a_garden_single_to_a_genset_v12`, `engine::scaling::thin_hot_and_damp_air_takes_power_as_iso_1585_has_it`; less: `engine::c9::eng_01_its_fuel_goes_where_a_real_engines_goes` |
| `CP_EXHAUST`, `gas.rs` | `1120.0` | Exhaust's constant-pressure specific heat at 600–900 K, J/(kg·K): air's 1,051–1,121 (same table), raised for the products' water and CO₂ (an estimate). | more: `engine::c9::eng_01_its_fuel_goes_where_a_real_engines_goes`, `engine::faults::a_clogged_filter_a_starved_rail_and_oil_in_the_air`, `engine::faults::lost_compression_costs_torque_and_the_gas_goes_where_the_hole_leads`, `engine::fitted::a_dead_plug_kills_the_catalyst` and 13 more; less: `engine::blown::a_supercharger_does_not_lag`, `engine::c9::eng_01_its_fuel_goes_where_a_real_engines_goes`, `engine::faults::lost_compression_costs_torque_and_the_gas_goes_where_the_hole_leads`, `engine::fitted::a_dead_plug_kills_the_catalyst` and 10 more |
| `PORTS`, `spec/fuel.rs` | `(0.5, 0.25)` | The share of a liquid fuel that has evaporated in the ports by the time the valve shuts, and the share of its heat of evaporation that the air gave and not the walls (estimates of a port-injected engine). | more: `engine::fitted::each_fuel_gives_its_own_power` |
| `FLOODS`, `spec/fuel.rs` | `4.0` | The most fuel a cold start is given, over what its air needs (estimate). | none |
| `COLD`, `turboshaft.rs` | `(0.45, 0.3)` | How much of that a burner loses that is hardly under pressure, and the pressure over the air's outside, a share of it, that takes two thirds of that loss away (estimates). | more: `turboshaft::tests::a_weak_start_burns_it` |
| `PARTS`, `turboshaft.rs` | `[0.765, 0.85, 0.79]` | The parts' best efficiencies: compressor, its turbine and the power turbine; and the share of pressure lost in the burner. Estimates. | more: `turboshaft::tests::hot_and_high_it_has_little_left`, `turboshaft::tests::it_gives_what_it_is_rated_at`; less: `turboshaft::tests::a_weak_start_burns_it`, `turboshaft::tests::fuel_ahead_of_its_speed_surges_it`, `turboshaft::tests::hot_and_high_it_has_little_left`, `turboshaft::tests::it_gives_what_it_is_rated_at` and 1 more |
| `INERTIA`, `turboshaft.rs` | `0.010` | The gas generator's inertia with a compressor 0.16 m across, kg·m², by its size to the fifth, and what its pumps and bearings take of the full shaft power (estimates). | more: `turboshaft::tests::a_weak_start_burns_it`; less: `turboshaft::tests::a_weak_start_burns_it` |

- `air/blower.rs`: A Roots blower of `turn` m³ a turn at `ratio` turns of the crank's: 95 % full, its gaps 60 mm² for each litre a turn, 93 % of its drive passed on (estimates of a three-lobe automotive one's).
- `air/compressor.rs`: The shape's numbers (`Ψ_p` 1.30, `Ψ₀` 0.90, `Φ_s` 0.09, `Φ_ch` 0.30, `Φ_opt` 0.17, `η_max` 0.76) are estimates of a typical automotive centrifugal stage, not a published map.
- `air/compressor.rs`: The same stage with its blades eaten by dust, 0 new to 1: their leading edges blunt and their tips' gap wide, it gives a fifth less head and wastes a quarter of what it did well (estimates).
- `air/runners.rs`: A common one: 40° of crank, 150° a second, 1 bar (estimates).
- `air/turbine.rs`: A rotor scaled from the compressor wheel `diameter` (m), with a wheel and shaft's inertia as `8 × 10⁻⁵ (D / 60 mm)⁵` kg·m² and a bearing loss of 0.5 kW at 100,000 rpm for a 60 mm wheel, scaling as `D³`: both estimates (typical heavy-duty turbochargers; no published table in hand).
- `engine/cam_drive.rs`: What turns the camshaft (`machines-engines.md` §3): gears or a chain, which are taken to last, or a toothed rubber belt, which does not. - **It wears** by its hours, twice as fast for every 10 K over 90 °C (rubber's rule of ten) and ten times as fast with oil on it (estimates).
- `engine/cam_drive.rs`: Worn out, it parts. - **It jumps a tooth** when it is slack or the engine is wrenched backwards: the valves then open and shut late by that angle, and the cylinders fill the worse for it, `1 − (φ / 60°)²` of what they should (an estimate). - **Parted, the cam stands** with some valves open in every cylinder's turn: nothing is trapped, nothing burns, and the crank runs down.
- `engine/condition.rs`: What does it (each constant marked `estimate` is one;
- `engine/condition.rs`: McGeehan, Gilmore and Thompson, SAE 881688, 1988), a hard one by a two-hundredth of that (estimate).
- `engine/fuel.rs`: The ECU's start of injection: its aimed start of combustion less the delay it estimates at the motored TDC state (Wolfer's correlation, `combustion::diesel_delay`), with the glow `aid` (K) and the `cooling` (K) of what of the spray goes in over that delay, half of it on the mean.
- `engine/lighting.rs`: No two sparks need the same: it is spread by a seventh either way (estimate), so that a weak ignition misses now and then before it misses always. - **What there is.** A coil's open voltage goes with its battery's.
- `engine/lighting.rs`: Its open voltage at `omega`, kV, and its resistance, Ω (estimates: 30 kV and half a megohm for a coil, twice that for a flywheel magneto, whose voltage rises slower).
- `engine/recirculate.rs`: The rates are **estimates** (`docs/decisions.md` §1166).
- `engine/resting.rs`: The bands are **estimates** (`docs/decisions.md` §1165).
- `engine/scaling.rs`: Every specification is an estimate of its class.
- `engine/slow.rs`: For a cylinder of `bore`, m: an exhaust valve of 0.35 of it lifted 1/75 of it, 0.7 of the slit effective, from 50° before the top to 70° past it (an estimate of the class: a lift of 1 to 3 mm late in compression).
- `engine/slow.rs`: In a pipe of `bore`, m, half a metre of it to the turbine: it leaks a hundredth of the pipe, and its relief valve holds 3.5 bar (estimates of the class: exhaust brakes are held to 3 to 5 bar).
- `engine/spec.rs`: The defaults below that carry no citation are estimates, listed as such in `docs/decisions.md` §219.
- `engine/spec.rs`: The start of combustion the ECU aims for, rad from firing TDC (negative before): it injects earlier by the ignition delay it estimates at the motored TDC state, at most 40° before TDC.
- `engine/turbo.rs`: Each number is an estimate (`docs/decisions.md` §608).
- `exhaust/after.rs`: `E_p/R` 10,000 K for NO₂-assisted passive regeneration) and their rate constants (an O₂ regeneration halving the load in about 5 minutes at 625 °C, a passive one in about 50 minutes at 375 °C) are **estimates** in the range the literature reports, not a fit; so are the pressure drops (`Dpf::sized`) and the SCR's window.
- `exhaust/after.rs`: The oil the engine burns leaves a hundredth of itself as ash (the most ACEA E6 and API CK-4 allow), which never burns and, packed at the channels' ends, chokes as a fifth of its weight of soot would (an estimate).
- `exhaust/after.rs`: A line for a diesel whose exhaust at its rating is `rated` (m³/s at 700 K): the catalysts, a filter of 1.8 times the 6.7 L six's displacement at its 0.9 m³/s, and a silencer, all in proportion (estimates).
- `exhaust/formation.rs`: `e₀` is fitted to a Caterpillar C9's test sheet (DM8501, 250 kW at 1,800 rpm: 11.3 to 18.8 g/kg from a tenth of the load to all of it), which this follows within a quarter; the sheet's particulates, 0.5 to 1.2 g/kg, are where `s₀` = 1 g/kg came from an estimate.
- `exhaust/formation.rs`: The flame's line (2,310 K from 298 K, 0.62 K more for each kelvin of the charge's), its 214 K, `k_s` 400 and the rich side's fall are **estimates**.
- `exhaust/formation.rs`: White smoke is the unburnt fuel while the exhaust is under 500 K (it condenses); blue smoke is oil mist carried with the blow-by, 1 % of its mass (an estimate).
- `exhaust/formation.rs`: The same for a spark engine's, whose fuel has met its air before it burns: next to none until the mixture is so rich that some of it finds no oxygen at all, a seventh over (Heywood 2018, §11.5.1: a premixed flame soots past a carbon to oxygen ratio of about a half; its steepness and the little it makes otherwise are **estimates**).
- `exhaust/mouth.rs`: The silencer's gas smooths it as a vessel behind an orifice does, by `1 / √(1 + (2π f τ)²)`, with `τ = 2 V Δp / (γ p Q)` for its room `V`, the drop `Δp` over its way out and the flow `Q`: an idling engine puffs, one at full load blows a steady jet. - **Smoke:** Beer and Lambert's law over the mouth's width with 8.7 m²/g for soot (Mulholland and Croarkin, *Fire and Materials* 24, 2000) and `3 / (ρ d)` for drops of …
- `exhaust/mouth.rs`: The pipe and silencer of an engine of `litres` that turns at `rated` rad/s at most: its gas at 700 K leaves at 40 m/s at full breath, and its silencer holds four times its swept volume; its skin loses 8 W/(m²·K) from 1.5 m² on two litres (estimates of usual practice).
- `exhaust/runner.rs`: The cast manifold of an engine of `litres` that turns at `rated` rad/s at most, at `t` K: its gas goes by at 130 m/s and 1,000 K at full breath, over 0.06 m² inside and 0.09 outside of 5 kg on two litres (estimates of usual practice).
- `exhaust/three_way.rs`: The light-off, how it moves with age and how long it lasts at 850 °C are **estimates** (`docs/decisions.md` §1167).
- `exhaust/three_way.rs`: One for an engine of `litres` whose exhaust at its rating is `rated`, kg/s, at `t`, K: a litre of cordierite for each litre of the engine, 0.5 kJ/K each with its can, dropping 3 kPa (estimates).
- `friction/bearings.rs`: **All of these numbers are estimates** (no public source in hand): the bearings' share of friction 0.3 (Heywood 2018, Fig.
- `friction/chen_flynn.rs`: The Stribeck factor's form and its 1 m/s scale are an estimate that gives the design's "about 1.3×" at cranking and under 1 % above 10 m/s.
- `friction/chen_flynn.rs`: Chen–Flynn's coefficients carry no size: they stand for an engine of automotive bore, taken here as 85 mm (an estimate; the design's coefficients cite no bore).
- `friction/oil.rs`: Typical published product values: a 15W-40 heavy-duty diesel oil 110 and 14.8 mm²/s, a 5W-30 68 and 11.5 mm²/s (measured ones: 105.1 and 13.65 for a 15W-40, 66.8 and 11.7 for a 0W-30, Anton Paar's wiki, whose curves the fit follows, `friction/tests.rs`; the middles of SAE J300's 100 °C bands, 12.5–16.3 and 9.3–12.5, with a viscosity index near 140 and 165; estimates for a "typical" oil, not one product).
- `gas.rs`: 4.10, read as about 0.25): an estimate for a lean diesel charge, one gas for burned and unburned alike.
- `governor/flyweights.rs`: The figures are **estimates** of a small engine's (`docs/decisions.md` §1168).
- `spec/fuel.rs`: How much of a fuel evaporates before the valve shuts and out of what, and how much longer natural gas burns, are **estimates** (`docs/decisions.md` §1165).
- `spec/fuel.rs`: Its flame is the slowest: a tenth longer over the charge (estimate).
- `turboshaft.rs`: The parts' efficiencies are **estimates** for this size of engine; the power that comes of them is a check, not an input. - **Surge.** Fuel given faster than the shaft can follow raises `p₃` past what the compressor holds: its flow turns back, the pressure falls out of the front, and it catches again, some times a second, until the fuel comes off.
- `turboshaft.rs`: Low speeds are the worst, so a bleed valve lets air off below nine tenths of full speed, as such engines have. - **Flame.** It lights by its igniter where the mixture burns, and goes out where there is too little fuel or too little air for it (0.4 % and 8 % of the air by mass; estimates). - **Heat.** The first blades follow the gas about them in seconds.

## kn-fire

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `DENSITY`, `aluminium.rs` | `2_700.0` | Its density, kg/m³, its specific heat about 200 °C, J/(kg·K), and how black a sooted sheet of it is (an estimate: clean, it is 0.05 to 0.3). | none |
| `GAS`, `cells.rs` | `15e6` | The gas's own heat of combustion, J/kg (estimate: a mixture of hydrogen, carbon monoxide, hydrocarbons and carbon dioxide with electrolyte's vapour). | more: `cells::tests::a_smothered_cell_vents_all_the_same`; less: `cells::tests::a_smothered_cell_vents_all_the_same` |
| `GLOWS`, `cells.rs` | `873.15` | The cell temperature that throws dust hot enough to light its gas (estimate). | more: `cells::tests::a_cell_burns_as_larssons_did` |
| `PACKED`, `crown.rs` | `0.15` | Burnable needles and twigs in a cubic metre of crown, kg, what they give, J/kg, and how long a crown's fire lasts, s (estimate: burning conifers of a few metres flare for half a minute). | more: `crown::tests::a_low_dry_crown_lights_first`; less: `crown::tests::a_low_dry_crown_lights_first` |
| `BARK`, `crown.rs` | `300.0` | A flake's density, kg/m³, and drag as it tumbles flat, air's density, and how fast each of its sides glows away, m/s (all three estimates; | more: `crown::tests::brands_carry_it_on`; less: `crown::tests::brands_carry_it_on` |
| `LEAKS`, `extinguisher.rs` | `0.02` | What is lost of a sound one's pressure a year (an estimate: it stays in the gauge's green for ten). | more: `extinguisher::tests::a_bottle_of_powder_lasts_a_quarter_of_a_minute`; less: `extinguisher::tests::a_bottle_of_powder_lasts_a_quarter_of_a_minute` |
| `COOLS`, `kindling.rs` | `0.2` | How fast what was warmed cools again once nothing warms it, 1/s (estimate: a blade does within seconds). | none |
| `AIR`, `solid.rs` | `15.0` | A hot surface's convective loss to still air, W/(m²·K) (estimate). | more: `solid::tests::rubber_lights_as_a_thick_solid`; less: `solid::tests::it_cools_and_lights_again` |
| `CREEP`, `solid.rs` | `0.5e-3` | How fast flame creeps over a surface at 20 °C, m/s (estimate). | none |
| `RUNS`, `solid.rs` | `0.03` | The most it runs, over a surface about to light, m/s (estimate). | none |
| `RUBBER`, `solid.rs` | `Self { ignition: kelvin(664.0), inertia: 0.78e6, rate: 0.025, heat: (32e6, 0.8) }` | Tyre rubber: 0.025 kg/(m²·s) and 32 MJ/kg (the design's §7.2), efficiency 0.8 (estimate). | more: `solid::tests::a_tyre_burns_out`, `solid::tests::it_cools_and_lights_again`, `solid::tests::rubber_lights_as_a_thick_solid`; less: `solid::tests::a_tyre_burns_out`, `solid::tests::rubber_lights_as_a_thick_solid` |
| `PLASTIC`, `solid.rs` | `Self { ignition: kelvin(645.0), inertia: 1.2e6, rate: 0.020, heat: (43e6, 0.85) }` | Polypropylene and polyethylene, a machine's tanks, guards and covers (the same: 0.020 kg/(m²·s) and 43 MJ/kg, efficiency 0.85 (estimates). | none |
| `WOOD`, `solid.rs` | `Self { ignition: kelvin(623.0), inertia: 0.16e6, rate: 0.011, heat: (13e6, 0.9) }` | Dry softwood (Janssens 1991, the same database: 0.011 kg/(m²·s) and 13 MJ/kg of what burns off, efficiency 0.9 (estimates). | none |
| `BURNS_AWAY`, `sparks.rs` | `4e-4` | How much hotter than the air a fleck must be, over what the tests' fuel asked, where the fuel holds more water: its heat of preignition again. How fast a burning fleck burns in from its surface, m/s, and the wettest fuel one lights (estimates, after Bell). | none |
| `AFLOAT`, `spill.rs` | `0.16e-3` | The depth it runs out to on water, m (**estimate**), the water that floats a square metre of it, kg, and how long that takes to run off, s. | none |
| `DEEP`, `spill.rs` | `5e-3` | The depth from which a pool burns as a deep one, m (estimate). | none |
| `EDGE`, `spill.rs` | `0.15` | How fast a spill's edge runs out, m/s (estimate). | more: `spill::tests::a_litre_runs_out_thin_or_stands_in_a_sump`; less: `spill::tests::a_litre_runs_out_thin_or_stands_in_a_sump` |
| `COLD`, `water.rs` | `0.4` | The most a fog takes off the burning of one that does (**estimate**). | none |
| `BOILS`, `water.rs` | `(0.1, 0.5)` | The share of a jet and of a fog that boils off on the face it hits (**estimates**; the rest runs off). | none |

- `detector.rs`: How slowly it follows the gas, √(m·s): a cable 4 mm thick (an estimate).
- `dust.rs`: The rush out stirs what has not burnt, and it burns twice as fast from then on (an estimate, which puts the pressures that this gives with the panels of EN 14491's formula within a factor of two of that formula's).
- `sparks.rs`: Bell's drops of mild steel sparks lit grass at every moisture he tried, up to 80 %, in two of five drops at the wettest; here they light up to 60 %, an estimate.
- `sparks.rs`: The temperature its own burning holds a fleck at, where it burns: iron burning in air, an estimate from the white of a grinder's sparks and iron's boiling point.

## kn-flood

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `HOLDS`, `air.rs` | `880.0` | The heat a cubic metre of it holds for each kelvin at the pressure of one atmosphere, J/(m³ K), and what each square metre round it takes for each, W/(m² K): still air against walls and water (an estimate). | more: `air::tests::shut_in_air_holds_the_sea_out_until_a_hatch_opens` |

## kn-hydro

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `GAP`, `gland.rs` | `150e-6` | The gap with the nut slack, m, the stress that closes it to a third, Pa, what a full turn of the nut adds, Pa (estimates for flax that give the trade's few drops a minute at a turn and a half). | more: `gland::tests::it_drips_as_it_should`; less: `gland::tests::it_drips_as_it_should` |
| `COOLS`, `gland.rs` | `2.5` | What carries its heat away by the shaft and the tube, W/K, and what it holds, J/K, for a shaft of 50 mm (estimates); it goes with the size. | none |
| `WEARS`, `gland.rs` | `6e-17` | How fast it wears, m of gap a metre slid under a pascal: a turn of the nut in some 200 hours' running (an estimate). | none |
| `FASTEST`, `mooring.rs` | `4.0` | The fastest an anchor is dragged, and how fast one sinks, m/s (estimates). | none |

- `gland.rs`: What has charred wears the shaft: a groove of a tenth of a millimetre in a minute or so (an estimate).
- `mooring.rs`: Bare rock: no anchor digs in, and only its weight rubs (an estimate).
- `propeller/pitting.rs`: How fast that is at one speed is an estimate, [`RATE`]: published rates go from nothing to millimetres in tens of hours on fast craft.
- `propeller/ventilation.rs`: How it comes in between is this crate's estimate: in a straight line from none of the blades' area at `h/R` 1.2 to all of it at nothing, and gone by an advance ratio of 0.5.

## kn-impact

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `TAKEN`, `breaking.rs` | `0.8` | The share of a blow's energy that gets past the steel's end into the concrete; the rest goes back up the steel (an estimate). | more: `breaking::tests::a_point_goes_as_deep_as_its_work_takes_it`; less: `breaking::tests::a_point_goes_as_deep_as_its_work_takes_it` |
| `CANOPY`, `glazing.rs` | `Self::Acrylic { crack: 12.0, breaks: 45.0 }` | A light aircraft's 6 mm canopy (estimates). | less: `glazing::tests::plastic_panes_bow_and_crack_where_glass_is_gone` |
| `CAR`, `handle.rs` | `Self { bar: (Kilograms::new(0.2), Meters::new(0.08)), grip: Meters::new(0.12), release: …` | A car's outside pull handle: a 0.2 kg bar 180 mm long on a pivot at its front end, pulled at 120 mm, 29 mm of travel there, the pawl clear two thirds of the way. The bar's size and the pawl's drag are estimates: half the striker's load on a pawl 15 mm from its pivot, at a friction of 0.15. | more: `handle::tests::a_handle_holds_past_thirty_g_and_takes_a_hand_to_pull`; less: `handle::tests::a_handle_holds_past_thirty_g_and_takes_a_hand_to_pull` |

## kn-implicit


- `rope.rs`: Slack-side tension estimate, N, when slipping.

## kn-lod-systems

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `BACKS`, `stat/drive/gears.rs` | `0.9` | The share of its engine's top speed that a gear under the one it is in would have to turn it at, or less, for a driver to change down: from any faster they would be at the top again at once, and change back up (an estimate). | not moved yet |

## kn-net-ac

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `ARC`, `breaker.rs` | `30.0` | What an arc between a pole's open contacts stands at, V, in a miniature or a moulded case's chutes past what they can stretch (estimate). | more: `tests::a_breaker_past_what_it_can_break_burns_out`; less: `tests::a_breaker_past_what_it_can_break_burns_out` |
| `DIES`, `breaker.rs` | `50.0` | The current an arc goes out at, A (estimate). | none |
| `DRAWS`, `current_transformer.rs` | `0.03` | What a closed core draws at its knee, A of its secondary (**estimate**: | more: `current_transformer::tests::its_open_ends_are_dangerous`; less: `current_transformer::tests::its_open_ends_are_dangerous` |
| `DISTRIBUTION`, `magnetising.rs` | `Self { no_load: (0.01, 0.001_5), knee: 1.2, air: 0.16, remanence: 0.7, resistance: 0.004 }` | A distribution transformer of some hundreds of kVA: 1 % and 0.15 % at no load, a knee at 1.2 and a remanence of 0.7 (estimates of the class), and as much air-core reactance and resistance as give the inrush that its makers state: a first peak of 10 to 12 times its rated current, half that 0.2 to 0.35 s later (Schneider Electric, *MV design guide*, transformer protection, 250 to 1,000 kVA). | more: `magnetising::tests::it_is_quiet_at_rest_and_loud_when_switched_on`; less: `magnetising::tests::it_is_quiet_at_rest_and_loud_when_switched_on`, `magnetising::tests::its_inrush_is_the_equations` |
| `DRAG`, `motor/plate.rs` | `0.05` | The share of its losses at full load that its bearings and fan take (estimate; with [`STATOR`] it gives twelve catalogue motors' efficiency at half and three-quarter load within a point). | none |
| `THRESHOLD`, `soft_starter.rs` | `1.0` | The thyristors' on-state threshold voltage, V (an estimate for a line-frequency thyristor). | none |
| `HOLDS`, `surge_protector.rs` | `40.0` | What the block and its plates hold, J/K, and give the air round them, W/K (**estimates**: | none |

- `inrush.rs`: A contactor's of `rated` current (**estimate**: 0.06 N an ampere as they touch, as makers' springs come to; silver tips of 4 mm radius that touch on 0.15 mm).

## kn-net-dc

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `BRUSHES`, `alternator.rs` | `(2.5e8, 1.5e10)` | The charge through its slip rings, C, and their turning, rad, that each alone would wear its brushes out: some 5,000 hours at 6,000 rpm together (an estimate of the class). | more: `tests::machines::an_alternators_brushes_wear_out_and_its_field_dies`; less: `tests::machines::an_alternators_brushes_wear_out_and_its_field_dies` |
| `LOOM`, `contacts.rs` | `Self { mass: Kilograms::new(0.15), friction: Newtons::new(9.0), pull: Newtons::new(2.0), …` | A sealed two-row plug of a vehicle's loom (estimates of the class: | none |
| `WARMS`, `fast_charger.rs` | `330.0` | One pin's heat capacity with its cable's end, J/K, and what it loses to the air and along the cable, W/K (for 500 A in an uncooled cable's plug, estimates: | none |
| `HOLDS`, `fuse.rs` | `[32.0, 250.0]` | What each kind holds off, V, and what an arc over its own voltage meets in the wires and its roots, Ω (estimate); the current it dies at, A. | more: `tests::a_cars_fuse_burns_on_behind_four_hundred_volts`; less: `tests::a_cars_fuse_burns_on_behind_four_hundred_volts` |
| `AIR`, `insulated.rs` | `18.0` | What still air takes from so thin a wire, W/(m² K), the shine of its insulation, and the share of both left it in a loom (**estimates**; the first two give a 1 mm² wire alone some 20 A for a rise of 50 K, as wire tables do). | less: `tests::insulated::it_carries_what_wire_tables_say` |
| `FLOWS`, `insulated.rs` | `(433.15, 600.0, 5.0)` | Where the copper sinks through it in ten minutes, K, the time, s, and how many kelvins halve that; and where it is still too stiff to (**estimates**). | more: `tests::insulated::the_wrong_fuse_lets_it_melt`; less: `tests::insulated::the_wrong_fuse_lets_it_melt` |
| `TOUCH`, `insulated.rs` | `5e-3` | What two bare wires pressed together are, Ω (**estimate**). | none |
| `STARTS`, `logic_unit.rs` | `1.5` | How long it takes to start, s (an estimate; makers' take one to ten). | none |
| `BETWEEN`, `reel.rs` | `14.0` | What a layer gives the one over it, W/m²K, and what the outside gives the air (**estimates**: | none |

- `battery.rs`: A tenth of the charged battery's resistance is taken as that part (an estimate), so it doubles by a tenth of its charge, stands at eleven times by a hundredth, and at none left passes next to nothing.
- `lifting_magnet.rs`: Its turns, faces and heat are estimates of the class; its currents and its cooling are the table's.
- `solenoid.rs`: The sizes are estimates of the class; they put its pull-in at 7.1 V and its letting go at 7.0 V, and a pull-in from 12 V takes some 10 ms.

## kn-net-fluid

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `COACH`, `gas/bellows.rs` | `Self { height: Meters::new(0.200), area: SquareMeters::new(0.13), taper: 0.0, volume: …` | A coach's, under one side of its body on a bogie: Its height and the rubber it comes down on 25 mm lower are estimates. | none |
| `PAVING`, `gas/hammer.rs` | `Self { bore: Meters::new(0.040), stroke: Meters::new(0.074), piston: …` | A 22 kg paving breaker. Its bore and stroke give the maker's 26 L/s of free air and 1,500 blows a minute at 6 bar (Atlas Copco TEX 190 PE); the piston's mass, the return's share and the shank's are estimates. | more: `tests::tools::a_breaker_strikes_at_its_makers_rate`; less: `tests::tools::a_breaker_strikes_at_its_makers_rate` |
| `RINGS`, `gas/piston.rs` | `0.006` | What its rings let past at one bar over the crankcase, a share of its stroke (**estimate**). | none |
| `WARMS`, `gas/piston.rs` | `0.25` | How far the head warms the air that comes in and cools what goes out, shares of the difference (**estimates**). | more: `tests::pistons::it_gives_and_takes_what_a_workshop_one_does` |
| `INTO_HEAD`, `gas/piston.rs` | `0.33` | The share of the squeezing that goes into the head's metal (**estimate**). | more: `tests::pistons::it_gives_and_takes_what_a_workshop_one_does` |
| `RUBS`, `gas/piston.rs` | `(0.25e5, 0.06)` | What it rubs away: a mean pressure over the strokes, Pa, and a share of the squeezing (**estimates**: together a sixth at full pressure). | more: `tests::pistons::it_gives_and_takes_what_a_workshop_one_does` |
| `BAKES`, `gas/piston.rs` | `(453.15, 10.0, 20_000.0 * 3_600.0)` | The air's temperature past which the oil in it bakes onto the valves, K, how many kelvins double that, and how long a valve lasts there, s (**estimates**: makers ask for it to stay under 180 to 200 °C, and mineral oil ages twice as fast every 10 K). | less: `tests::pistons::it_gives_and_takes_what_a_workshop_one_does`, `tests::pistons::past_its_duty_its_valves_coke` |
| `EXPONENT`, `gas/screw.rs` | `1.2` | The squeezing's exponent with oil in it, and the inlet's pressure with its valve shut, as a share of the air's (estimates). | more: `tests::tools::a_screw_compressor_delivers_and_unloads`; less: `tests::tools::a_screw_compressor_delivers_and_unloads` |
| `AGES`, `hose.rs` | `(0.055, 15.0)` | A year of rubber's life: at 70 °C and no ozone, the share of its strength a hose loses in a year, and how much of a year's heat a rise of 15 K is worth (estimates fitted to makers' advice that a hose is changed at six to eight years in the heat of an engine bay). | none |
| `OZONE`, `hose.rs` | `0.4` | What ozone of a part in a hundred million adds to that, a year (estimate of the class). | none |
| `SPLIT`, `hose.rs` | `0.25` | How much of its bore a split opens (estimate: a pinhole to a slit along it). | none |
| `WEEPS`, `hose.rs` | `6e-8` | What a crimp pulled fully out weeps, m³/s at 100 bar (estimate: a drop a second is some 5e-8). | none |
| `CHARGE_PUMP`, `hydrostat.rs` | `(0.85, 0.1)` | The charge pump's hydromechanical efficiency and slip (a gear pump's, estimated). | none |
| `MOST`, `oil/aerated.rs` | `0.3` | The most air that oil carries and is still oil, as a share of it at the atmosphere's pressure (an estimate). | none |
| `HEAVY`, `oil/hammer.rs` | `Self { mass: Kilograms::new(1_800.0), tool: Meters::new(0.140), flow: …` | An 1,800 kg breaker for a 20 to 25 t excavator (Epiroc EC 140, its long stroke); the share its tool gets is an estimate. | none |
| `LIGHT`, `oil/hammer.rs` | `Self { mass: Kilograms::new(300.0), tool: Meters::new(0.080), flow: …` | A 300 kg breaker for a backhoe loader or a 5 t excavator (Epiroc SB 302); the share its tool gets is an estimate. | none |
| `MACHINE`, `oil/pilot.rs` | `Self { play: 0.1, start: Pascals::new(5.8e5), end: Pascals::new(19e5) }` | An excavator's or a loader's: 5.8 to 19 bar past a tenth of its travel (Rexroth 4TH6, control curve 06; the play is an estimate). | more: `tests::oil::a_joystick_moves_a_spool_by_its_pilot_pressure`; less: `tests::oil::a_joystick_moves_a_spool_by_its_pilot_pressure` |
| `DEAD`, `oil/steering.rs` | `0.035` | How far the wheel turns the spool before its way opens, and to its stop in the sleeve, rad (2° and 12°, estimates of the class). | more: `tests::oil::steering::its_slopes_are_its_flows` |
| `SIZE_6`, `sectional.rs` | `Self { push: Newtons::new(70.0), spring: (Newtons::new(20.0), Newtons::new(32.0)) }` | A size 6 valve's wet-pin DC solenoid (estimates of the class). | less: `tests::oil::ends::its_oil_shuts_its_spool` |

- `gas/piston.rs`: A pump of `pistons` in one stage that sweeps `swept` a turn, run at `speed`: a twentieth left over its pistons, and fins for some 60 % of the time at 8 bar (**estimates**, from makers' sizes).
- `gas/screw.rs`: An air end that delivers `free` at `rated` gauge pressure with its rotor at `speed` rad/s: nine tenths of what it traps, as ones of a few cubic metres a minute do, its ports cut for the pressure, 0.88 of its work reaching the air, and its regulator shut 1.5 bar over it (estimates).
- `hose.rs`: The volume its swelling holds at `p` beyond its own, by a hose's compliance of some 0.6 % of its volume a hundred bar (estimate of the class, from the softening a long hose puts in a brake pedal).
- `oil/steering.rs`: One of `cc` cm³ a turn made for `lpm` L/min, `amplified` times its gerotor's flow in all (2 N·m to its stop, and 5 mL/min of slip a bar: estimates of the class).

## kn-person


- `input/intent.rs`: The intent of `input` for a person looking along `look` at `pace`, no faster than `top_speed` (fatigue's limit, `kn_person_physio::fatigue::Effects`): the movement axes turned by the look's yaw, their length held to 1, at the pace's speed or the sprint's; crouched, at the slow pace at most (estimate, §465).

## kn-person-balance

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `LIMP`, `fall/machine.rs` | `0.01` | What is left of the joints' stiffness with every muscle slack, over their standing stiffness: the tissue's own, some 10 N·m/rad at a hip in the middle of its reach (estimate). | none |
| `AFLOAT_TIME`, `fall/machine.rs` | `1_000` | A fall into water is over this long after it began, ms, moving or not (estimate, `docs/decisions.md` §962). | a count or a choice, not moved |
| `LANDING_TIME`, `fall/machine.rs` | `300` | A landing's knee bend lasts this long before standing again, ms: estimate (`docs/decisions.md` §344). | a count or a choice, not moved |
| `ON_ALL_FOURS`, `fall/machine.rs` | `0.40` | The push-up stage ends with the centre of mass this high over standing: estimate (`docs/decisions.md` §344). | more: `fall::tests::settle_and_get_up` |
| `ON_KNEES`, `fall/machine.rs` | `0.32` | On hands and knees it stands at least this high, over standing: estimate (`docs/decisions.md` §539). | none |
| `PROGRESS`, `fall/machine.rs` | `0.02` | The least rise that counts as progress, over the standing height: estimate. | none |
| `HALTED`, `fall/machine.rs` | `100` | How long without progress the push-up has come as far as it will, ms (estimate, `docs/decisions.md` §711). | a count or a choice, not moved |
| `HEEL_REACH`, `lipm/strategy.rs` | `0.85` | The share of the heel's distance behind the ankle the centre of pressure reaches: estimate. | none |
| `TOE_REACH`, `lipm/strategy.rs` | `0.80` | The share of the toe's distance ahead of the ankle it reaches: estimate. | more: `lipm::tests::per02d_feet_in_place_limit`, `lipm::tests::per02e_lean_and_release`; less: `lipm::tests::per02d_feet_in_place_limit` |
| `QUIET_LEAD`, `lipm/strategy.rs` | `0.0228` | How far ahead of the ankles the centre of mass stands in quiet stance, over the stature: Winter, "Human balance and posture control during standing and walking", *Gait & Posture* 3, 1995; estimate). | none |
| `REACTION`, `lipm/strategy.rs` | `0.10` | A recovery step's reaction, from the disturbance to the foot's lift-off: estimate (`docs/decisions.md` §341). | more: `lipm::tests::per02e_lean_and_release` |
| `SWING`, `lipm/strategy.rs` | `0.20` | A recovery step's swing: estimate (§341). | more: `lipm::tests::per02e_lean_and_release`; less: `lipm::tests::per02e_lean_and_release` |
| `LONGEST_STEP`, `lipm/strategy.rs` | `0.49` | The longest recovery step, ankle to ankle, over the stature: estimate (§341). | more: `lipm::tests::per02e_lean_and_release`; less: `lipm::tests::per02e_lean_and_release` |
| `SIDE_REACH`, `platform/ride.rs` | `0.80` | The share of the sole's half-width the centre of pressure reaches sideways: estimate, as along it. | none |
| `HEEL_AT`, `sole.rs` | `0.12` | Where the four points lie along the sole from the heel, over its length: estimate (`docs/decisions.md` §343). | none |
| `BALL_SPREAD`, `sole.rs` | `0.35` | How far the ball's points lie either side of the sole's middle, over its width: estimate. | none |
| `BED_FRICTION`, `water/wade.rs` | `0.5` | The boots' friction on a wet river bed: estimate (`docs/decisions.md` §343). | more: `water::tests::per07b_sweep` |

- `lipm/strategy.rs`: The ankle and hip strategies, and the numbers a standing person balances with. - **Ankle:** the centre of pressure moves within the sole's functional range, 85 % of the way to the heel and 80 % of the way to the toe (estimates; with §1.2's boot they give the research's −0.047 to +0.170 m about the ankle, `prevalidate-person.md` §2.1). - **Hip:** the trunk swung about the hips is a flywheel (Pratt et al.

## kn-person-body

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `HIP_SPAN`, `skeleton/layout.rs` | `0.10` | The hip joint centres' spacing over the stature: estimate (`docs/decisions.md` §339). | more: `skeleton::tests::wide_stance`; less: `skeleton::tests::wide_stance` |
| `SHOULDER_SPAN`, `skeleton/layout.rs` | `0.20` | The shoulder joint centres' spacing over the stature: estimate (`docs/decisions.md` §339). | none |
| `HEEL_BEHIND_ANKLE`, `skeleton/layout.rs` | `0.0313` | How far the heel lies behind the ankle, over the stature: 5.5 cm at 1.755 m (`prevalidate-person.md` §2.3; estimate). | none |

- `impact/severity.rs`: The reference values are the research's, to be calibrated against ASTM F1292 / EN 1177 drop data: estimates (`docs/decisions.md` §340).
- `impact/severity.rs`: `HIC₁₅` at the reference speed, 5.4 m/s (`prevalidate-person.md` §2.5; estimates).

## kn-person-crowd

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `DRIFT`, `crowd/agent.rs` | `20.0` | The time constant over which a statistical citizen's offset from their schedule dies away, s: long enough to be unseen past 300 m, short enough that a citizen is back on their schedule within a few minutes (estimate, `docs/decisions.md` §464). | none |
| `ASIDE`, `crowd/world/room.rs` | `1.0` | The fastest one is moved aside, m/s: a step to the side (an estimate). | not moved yet |
| `CATCH_UP`, `crowd/world.rs` | `0.5` | How far behind or ahead of their schedule a walker closes per second, 1/s (estimate, §464). | none |
| `ROOM`, `vehicles.rs` | `0.5` | Half a walker's breadth and the room they leave, m (an estimate). | less: `vehicles::tests::one_caught_in_the_lane_leaves_it_the_short_way` |

- `routes/plan.rs`: The ranges are estimates (`docs/decisions.md` §464): the town's real timetables are the world's, later.

## kn-person-interact

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `MOVE`, `climb.rs` | `0.15` | A limb's move at ease, s: a 4 m ladder's 14 rungs in about 8.4 s, a rung every 0.6 s (§3.2's 8–14 s and 0.5–0.7 s a rung, from memory there; estimate, `docs/decisions.md` §419). | less: `climb::tests::per12_three_points` |
| `MARGIN`, `climb.rs` | `1.25` | The margin a lone hand keeps on its cap before the other lets go (estimate, §419). | more: `climb::tests::per12_three_points` |
| `HANG`, `climb.rs` | `0.25` | How far the body's weight hangs out from the rungs, m (estimate, §419). | more: `climb::tests::per12_three_points` |
| `GUST_HEIGHT`, `climb.rs` | `1.0` | A gust's push's height over the feet, m (estimate, §419). | none |
| `INDEX_PUSH`, `grip.rs` | `Newtons::new(40.0)` | One index fingertip's push on a button, fresh (estimate, `docs/decisions.md` §430: the design gives no band; a push button resists 2.8–11 N under the fingertip (MIL-STD-1472H, push buttons), and this is a few times the most). | none |
| `ITERATIONS`, `reach.rs` | `12` | The damped least-squares steps (§2.2 gives 2; estimate, `docs/decisions.md` §419, §422: | a count or a choice, not moved |
| `INSIDE`, `reach.rs` | `0.995` | How far inside its reach the arm is aimed after a lean, as a share (estimate, §419). | more: `reach::tests::reaches_just_past_the_arm`, `reach::tests::reaches_leans_and_refuses` |
| `STAGGER`, `wheel.rs` | `0.5 * LIMIT` | How far both hands are carried together before one lets go to stagger them, rad: half the limit (estimate, `docs/decisions.md` §419). | none |
| `REGRIP`, `wheel.rs` | `Seconds::new(0.25)` | How long a hand takes to go home and grip again, s (estimate, §419). | none |

## kn-person-motion

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `WALK_RATIO`, `gait/cadence.rs` | `0.0064 / 1.755` | The walk ratio, step length over cadence, over the stature, (m / (steps/min)) / m: adults hold the ratio of step length to cadence near 0.0064 m·min across their walking speeds (Sekiya & Nagasaki, "Reproducibility of the walking patterns of normal young adults", *Gait & Posture* 7, 1998; the figure from memory, to verify), here over a 1.755 m stature (estimate: the ratio taken to scale with height). | none |
| `LONGEST_SWING`, `gait/cadence.rs` | `0.44` | The longest swing, s: a swing's time changes little with speed, the stance taking up a slower cadence (Perry & Burnfield 2010's free walk: 40 % of a 1.1 s cycle; estimate, `docs/decisions.md` §416). | none |
| `SLOWEST`, `gait/cadence.rs` | `0.3` | The slowest walk the walk ratio is used down to, m/s (estimate, §415): slower is a shuffle of the same steps. | more: `gait::tests::a_long_step_keeps_the_pace` |
| `WADING`, `gait/cadence.rs` | `[0.8, 0.5]` | The step and the swing of a walk through water, s (§637): people wade with long slow swings (Barela, Stolf & Duarte, "Biomechanical characteristics of adults walking in shallow water and on land", *J. Kinesiol.* 16, 2006: about half the cadence on land at chest depth; the figure from memory, to verify); estimates between that and land. | none |
| `SLOWEST_WADING`, `gait/cadence.rs` | `0.15` | The slowest wading step walked, m/s (estimate, §637). | none |
| `JUMP`, `gait/plan.rs` | `0.02` | The rise over one spacing that counts as a jump rather than a slope, m: steeper than about 63° (estimate, `docs/decisions.md` §415). | none |
| `FIT`, `gait/plan.rs` | `0.01` | How far in from a level's edges the sole is kept, m (estimate, §415). | none |
| `EDGE`, `gait/plan.rs` | `0.03` | The least drop walked up to before it is stepped down, and the least way to its edge that takes a step, m (estimates, `docs/decisions.md` §801). | none |
| `RISE_SPEED`, `gait/swing.rs` | `1.4` | The fastest the ankle rises, on average, from lift-off to its apex over the first half of a high step's swing, m/s (estimate, `docs/decisions.md` §468). | none |
| `HIGH_FACE`, `gait/swing.rs` | `0.25` | The highest face a swing steps up at its cadence's pace, m (estimate, §468): a stair's riser (150–200 mm) is stepped in stride; a truck's access step (up to ISO 2867's 400 mm) is a high step, taken slower. | none |
| `STEP_UP`, `gait/swing.rs` | `0.02` | How far the footfall's level must stand over the lift-off's for the swing to step up onto it, and how far the ground must drop from one sample to the next to count as a face, m (estimate, `docs/decisions.md` §468). | none |
| `STEEPEST`, `gait/swing.rs` | `0.7` | The steepest a slope is walked, rise over run between two samples; steeper it is a face (estimate, `docs/decisions.md` §960). | none |
| `ELBOW_POLE`, `limb/chain.rs` | `DVec3::new(-0.3, -1.0, 0.4)` | The elbow's comfortable pole: down, a little back and out (§2.2's "downward and slightly outward"; the mix is an estimate, `docs/decisions.md` §415). | none |
| `KNEE_POLE`, `limb/chain.rs` | `DVec3::new(1.0, 0.0, 0.1)` | The knee's: forward along the foot's heading, a little out (§2.1; estimate, §415). | none |
| `GRIP`, `limb/chain.rs` | `0.5` | Where the palm's grip point lies along the hand from the wrist, over the hand's length (estimate, §415: the middle of the palm). | none |

## kn-person-physio

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `FILLS`, `airway.rs` | `60.0` | How long it takes breathed water to fill the lungs, s (estimate). | more: `airway::tests::air_brings_them_round` |
| `BREATH_REST`, `fatigue/effects.rs` | `0.2` | Breathing at rest and near the sprint's metabolic rate, breaths a second: about 12 and 45 a minute (estimates, `docs/decisions.md` §461; no public source in hand for the curve between). | none |
| `HEAT_FROM`, `fatigue/reserve.rs` | `28.0` | The WBGT where heat starts to cut critical power, °C: ISO 7243's reference for acclimatised heavy work lies near 25–28 °C (ISO 7243:2017 Annex A); the cut grows linearly from here to 32 °C (estimate, `docs/decisions.md` §461). | more: `fatigue::tests::effects_and_heat` |
| `REFERENCE`, `fatigue/reserve.rs` | `Self { critical: Watts::new(820.0), reserve: Joules::new(64_000.0) }` | The reference active worker: 2016, from memory: to verify) and a 64 kJ reserve, about 16 kJ mechanical (`person-physiology-camera.md` §1.1; research estimates, `docs/research/prevalidate-person.md` §2.7). | more: `fatigue::tests::effects_and_heat`, `fatigue::tests::per_15_jog_and_sprint`, `fatigue::tests::per_15_reserve_drain_and_recovery`, `physio::tests::a_cold_carry_then_the_cab`; less: `fatigue::tests::effects_and_heat`, `fatigue::tests::per_15_jog_and_sprint`, `fatigue::tests::per_15_reserve_drain_and_recovery` |
| `ISOMETRIC_PER_NM`, `metabolic/rate.rs` | `0.4` | The holding cost of a joint torque, W metabolic per N·m held, before muscle's efficiency (estimate, no public source in hand: holding 20 kg at the hands, about 60 N·m over shoulders, elbows and wrists, costs about 100 W above standing). | more: `metabolic::tests::rest_and_work`; less: `metabolic::tests::rest_and_work` |
| `WATER_CONVECTION`, `thermal/two_node.rs` | `600.0` | Convection in water, W/(m²·K): about 40 times air's (`person-physiology-camera.md` §4.2's 600, an estimate). | none |
| `HOLDS`, `thermal/wet.rs` | `1.0` | What clothes hold when they no longer drip, kg on a square metre of skin for each clo: about their own weight (an estimate). | more: `thermal::wet::tests::rain_soaks_faster_in_a_wind`; less: `thermal::wet::tests::rain_soaks_faster_in_a_wind` |

- `metabolic/rate.rs`: The equation is fitted on level and uphill ground; a downhill grade is taken as level (estimate, `docs/decisions.md` §460), so going down never costs less than the flat.
- `metabolic/rate.rs`: A carried load runs as more body, and the terrain factor multiplies the moving terms as it does in Pandolf's (both estimates, §460); a downhill grade is level.
- `thermal/environment.rs`: The DuBois body surface area `A_D = 0.202 W^0.425 H^0.725` (DuBois & DuBois, "A formula to estimate the approximate surface area if height and weight be known", *Arch.

## kn-physics


- `world/kicks.rs`: `World::push_on` and `drive_on` bound a pushed link's and a driven link's own change, from their own mass or inertia, and carry it to the link's outboard links; a link elsewhere in the tree got a rigid estimate of a force's change, and none of a drive's.
- `world/now.rs`: Exact for a lone body; for a body on another link of a pushed tree it is the pushed link's motion carried to the body's place as if the tree were rigid, an estimate (#83), and the tree's own response (`kicks.rs`, #102) counts where it is larger.

## kn-rail

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `HOLDS`, `hotbox.rs` | `[26.0 * 465.0, 57.0 * 520.0]` | The heat its cup and its adapter hold, and its rollers, its inner rings and the journal, J/K: 26 kg and 57 kg of steel (estimates from the journal's own size). | more: `hotbox::tests::the_bearing_at_east_palestine_reads_as_its_detectors_did`; less: `hotbox::tests::the_bearing_at_east_palestine_reads_as_its_detectors_did` |
| `PASSES`, `hotbox.rs` | `50.0` | What passes between them through the rollers, W/K (an estimate: its core some 8 K warmer than its cup, sound). | more: `hotbox::tests::the_bearing_at_east_palestine_reads_as_its_detectors_did`; less: `hotbox::tests::the_bearing_at_east_palestine_reads_as_its_detectors_did` |
| `CLASS_F`, `hotbox.rs` | `Self { across: Meters::new(0.157), out: Meters::new(0.16), strength: Pascals::new(345e6) }` | A loaded American hopper's: 6½ by 12 in (AAR Class F), its load some 160 mm out from the hub (an estimate from its length), of Grade F steel, 345 MPa. | none |
| `ARC`, `pantograph.rs` | `40.0` | An arc's volts, and the rate that strips wear at: m³ a joule of rubbing, m³ a joule of the contact's heat, m³ a joule of arc (estimates fitted to plain carbon's some 100,000 km, with an arc's as Bucca and Collina found it dominate, *Wear* 2009). | none |
| `REFERENCE`, `pantograph.rs` | `Self { head: (Kilograms::new(7.2), 4_200.0, 10.0), arms: (Kilograms::new(15.0), 50.0, …` | EN 50318's reference one, with the air and the strips of its class (estimates). | more: `pantograph::tests::it_meets_en_50318s_reference`, `pantograph::tests::its_strips_wear_and_then_it_drops`; less: `pantograph::tests::it_meets_en_50318s_reference` |
| `GIVES`, `table/zones.rs` | `1.0e-5` | The depth the steel gives by, `ε`, m: an estimate, a tenth of what a loaded wheel is pressed into its rail. | none |

- `buckle.rs`: Ballast takes hold fast and reaches its peak slowly, some 6 mm on; this one's straight line to it is as stiff as it begins, 2 mm (an estimate that keeps to what the report's heated tracks stood).
- `buckle.rs`: A flash weld bears about steel's 880 MPa; a third of it is taken off for the winter's brittleness and the bending of the wheels over it (an estimate).
- `overhead.rs`: Its droppers are softer than the 10⁵ N/m there for the pieces of time taken here, and its arms' mass and its rubbing are estimates.

## kn-refrigeration

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `PICKUP`, `circuit.rs` | `Self { charge: Kilograms::new(0.65), compressor: Compressor { sweeps: …` | A pickup's: The sizes are estimates of usual practice; its switches are a usual dual switch's (0.20 and 3.14 MPa over the air's). | more: `circuit::tests::it_cools_and_dries_a_hot_day`, `circuit::tests::it_fails_as_its_charge_leaks_away`, `circuit::tests::its_switches_guard_it`; less: `circuit::tests::it_cools_and_dries_a_hot_day`, `circuit::tests::it_fails_as_its_charge_leaks_away`, `circuit::tests::its_switches_guard_it` |

## kn-storage

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `SPLIT`, `lead_acid/abuse.rs` | `0.336` | Water split by an ampere-hour, g (`M / 2F`), and what a flooded cell holds, g an ampere-hour of its rating (an estimate from 10 mL of acid of specific gravity 1.28, 37 % by weight). | more: `lead_acid::abuse::tests::an_overcharged_cell_boils_dry_and_is_topped_up`; less: `lead_acid::abuse::tests::an_overcharged_cell_boils_dry_and_is_topped_up` |
| `COVERS`, `lead_acid/abuse.rs` | `0.75` | The share of its water at which its plates begin to stand dry (an estimate). | more: `lead_acid::abuse::tests::an_overcharged_cell_boils_dry_and_is_topped_up` |
| `HARDENS`, `lead_acid/abuse.rs` | `0.70` | The charge below which sulphate hardens, and the rate a flat cell at 25 °C loses its plates at, 1/s: half of what is left in 90 days (an estimate), twice as fast each 10 K warmer. | more: `lead_acid::abuse::tests::a_battery_left_flat_sulphates` |
| `CRACKS`, `lead_acid/abuse.rs` | `0.3` | The share of ice that cracks a case (an estimate), and the time its acid takes to run out, s. | none |
| `FREEZING`, `lead_acid/freeze.rs` | `[(1.00, 0.0), (1.10, -7.8), (1.15, -15.0), (1.20, -27.0), (1.25, -52.0), (1.28, -68.0)]` | The freezing point of sulphuric acid electrolyte against its specific gravity, `(SG, °C)`. An estimate: the shape of the handbooks' tables, not checked against one (`docs/decisions.md` §184); the US Army's cold regions laboratory has about −10 °C at 1.10 (Diemand, *Cold Regions Technical Digest* 91-4, 1991). | more: `lead_acid::abuse::tests::a_flat_battery_left_in_a_hard_frost_cracks`, `lead_acid::tests::st02_a_flat_battery_freezes_and_opens`, `lead_acid::tests::st02_cold_cranking_holds_its_rating`; less: `lead_acid::abuse::tests::a_flat_battery_left_in_a_hard_frost_cracks`, `lead_acid::tests::st02_a_flat_battery_freezes_and_opens` |
| `THAW_MARGIN`, `lead_acid/freeze.rs` | `2.0` | How far above its freezing point frozen electrolyte must warm before it is liquid again, K (an estimate standing in for the latent heat). | none |
| `R1_SHARE`, `lead_acid/rating.rs` | `0.25` | The RC pairs against `R_0`, and their time constants at 25 °C (estimates within `machines-storage.md` §1.1's 1–15 s and 30–300 s). | more: `lead_acid::abuse::tests::a_charge_tapers_to_the_gassing`, `lead_acid::tests::it_falls_to_its_cut_off_when_a_real_one_does` |
| `SELF_DISCHARGE`, `lead_acid/rating.rs` | `0.03 / (30.0 * 86_400.0)` | Self-discharge at 25 °C, a fraction a second: about 3 % a month (an estimate in Linden & Reddy §23.3's range for lead-calcium grids). | none |
| `NMC`, `lithium/chemistry.rs` | `[ 3.00, 3.30, 3.45, 3.52, 3.57, 3.61, 3.64, 3.66, 3.68, 3.71, 3.74, 3.77, 3.81, 3.85, …` | NMC's open-circuit voltage, 0 to 100 % in 5 % steps (estimate). | more: `lithium::ageing::tests::measured_cells_fade_as_much`, `pack::tests::a_cold_fast_charge_ages_the_cells`, `pack::tests::a_pack_opens_as_its_insulation_goes`, `pack::tests::st03_a_weak_cell_sets_the_cut_off` and 1 more; less: `lithium::ageing::tests::measured_cells_fade_as_much`, `pack::tests::a_cold_fast_charge_ages_the_cells`, `pack::tests::a_pack_closed_onto_an_empty_load_welds_its_contactors_one_by_one` |
| `LFP`, `lithium/chemistry.rs` | `[ 2.90, 3.10, 3.20, 3.23, 3.25, 3.26, 3.27, 3.28, 3.285, 3.29, 3.295, 3.30, 3.305, 3.31, …` | LFP's (estimate): a steep start, a plateau from 3.20 to 3.34 V, and a steep finish. | none |
| `LTO`, `lithium/chemistry.rs` | `[ 1.80, 2.05, 2.15, 2.20, 2.23, 2.25, 2.27, 2.29, 2.31, 2.33, 2.35, 2.37, 2.39, 2.41, …` | LTO's (estimate). | none |
| `ACTIVATION`, `lithium/chemistry.rs` | `3500.0` | `E_a / R_u` of a lithium-ion cell's resistances, K (estimate: | none |
| `PRECHARGE`, `pack/bms.rs` | `(3.0, 0.95)` | How long pre-charge may take, s (**estimate**: some ten times what it takes, 200–500 ms), and the share of the pack's voltage the load must reach. | more: `pack::tests::a_pack_closed_onto_an_empty_load_welds_its_contactors_one_by_one`; less: `pack::tests::a_pack_closed_onto_an_empty_load_welds_its_contactors_one_by_one` |
| `RESTING`, `pack/bms.rs` | `0.01` | A pack's current below which its BMS counts it as resting and balances, A (an estimate: a current sensor's offset is of this order, and a cell's bleed is a few times it). | none |
| `LAGS`, `pack/fuse.rs` | `[0.02, 60.0]` | The notches' lag and the strip's, s, and the notches' share of the whole rise (estimates: a 350 A fuse for a car's pack melts on some 18,000 A²s, and at twice its rating in some 20 s). | none |
| `ROOTS`, `pack/fuse.rs` | `2e-3` | The arc's roots' resistance, Ω, and the current it goes out at, A (estimates). | none |
| `RATED`, `pack/poles.rs` | `(500.0, 1000.0)` | The current they are rated to break all their life, A, and how many times (TE Connectivity's EV200: 500 A; the count an **estimate**). | more: `pack::tests::a_dead_short_past_the_contactors_is_the_fuses`; less: `pack::tests::a_dead_short_past_the_contactors_is_the_fuses` |
| `SHARE`, `pack/spot.rs` | `0.01` | The spot's share of its cell (an estimate, as are the others below). | none |
| `NEAREST`, `pack.rs` | `1.5` | How much more than the mean of a fire's heat a pack's nearest cell takes (estimate). | none |
| `THICKENS`, `supercap.rs` | `(0.5, 293.15, 900.0)` | The electrolyte's share of the resistance at 20 °C, that temperature, K, and its Arrhenius slope, K (an **estimate**: | none |
| `SKIN`, `tank.rs` | `1e-3` | How much of a lying cylinder's liquid turns with it about its axis, of `m R²`: its skin on the wall (an estimate). | none |

- `lead_acid/abuse.rs`: The rate is an estimate: no measured one was found. - **Ice.** Water freezes out of the acid and leaves the rest stronger, so the ice grows as the cold deepens (`freeze::ice`), and past three tenths of it, which swells by a ninth, the case cracks.
- `lead_acid/kibam.rs`: How far the open-circuit voltage falls, V, as the available well nears the floor the cold leaves: a knee over the last 5 % of its level, to 0.35 V at the floor (`machines-storage.md` §6.3; the depth is an estimate that takes a cell from 1.94 V to about 1.6 V).
- `lithium/chemistry.rs`: Their open-circuit curves have the published shapes (NMC's slope, LFP's flat plateau, LTO's low plateau) but **no tabulated source in hand**: each point is an estimate, as are the RC pairs, the hysteresis and the activation energies (`docs/decisions.md` §185).
- `lithium/chemistry.rs`: The design's table and the estimates.
- `tank/reach.rs`: How much of a flow at `v` stops in a bore as its end wall turns it, under `g`: none of a gentle wave, that turns round whole, and all of one much faster than the wave, `F² / (1 + F²)` at the Froude number `F` (an estimate).

## kn-structure

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `ROUGH`, `fastening/flange.rs` | `5e-6` | How open a gasket that only just touches is, m (estimate). | none |
| `REBOUND`, `fastening/impact.rs` | `0.3` | The share of its speed the hammer keeps from the spring's push back (estimate). | none |
| `DRAWS`, `fastening/loosen.rs` | `0.81` | The share of its strength at which it draws while it is being tightened, and the share of its stretching length, taken as three of its diameters, by which it draws before it parts (estimates). | more: `fastening::tests::a_nut_is_turned_on_until_its_stud_draws`; less: `fastening::tests::a_nut_is_turned_on_until_its_stud_draws` |
| `GALLS`, `fastening/loosen.rs` | `0.004` | How far a galling thread slides over one and a half times what it galls at before it is as good as welded, m; how far it slides with nothing on it, dragging what has torn out along, for that to pile up 2.7 times as high, m (**estimates**, for a dry stainless nut that will not come off again by its second or third time on); and what share of the bolt's own twist strength it then holds with. | none |

- `fastening/flange.rs`: The roughness `r` that a slack gasket weeps through is an estimate.
- `fastening/loosen.rs`: A nut with nothing left to clamp rattles on, ten times as readily (an estimate), until it has walked off its thread.
- `fastening/peel.rs`: The bond at temperature `t`, its adhesive's glass transition at `glass`: past it the glue is a rubber, and holds a tenth of what it did (estimates of a structural epoxy's: 90 % lost, over some 25 K about the transition).

## kn-suspension

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `BOUND`, `axlebox.rs` | `20.0` | A coil on its solid, over its own rate: an estimate, stiff enough to stop it. | none |
| `Y25`, `axlebox.rs` | `Self { empty: NewtonsPerMeter::new(1.017e6), laden: NewtonsPerMeter::new(2.280e6), …` | The Y25's. Estimates: friction of 0.3 on its manganese steel, 10 mm of play across, inner coils met at 30 kN a box, and solid at 90 mm. | more: `axlebox::tests::a_full_wagon_meets_its_inner_springs`, `axlebox::tests::past_its_play_the_horn_holds_it`; less: `axlebox::tests::a_full_wagon_meets_its_inner_springs`, `axlebox::tests::past_its_play_the_horn_holds_it` |
| `LAND`, `damper.rs` | `0.4` | The length of the gap round its piston, over its bore: an estimate. | none |
| `GRIP`, `hands.rs` | `60.0` | How stiffly they hold it where they want it, N·m/rad, and what they damp it by, N·m·s/rad: estimates for braced arms. | more: `hands::tests::hands_wind_quickly_parked_and_steadily_at_speed`; less: `hands::tests::hands_wind_quickly_parked_and_steadily_at_speed` |
| `LOOSE`, `hands.rs` | `0.15` | What open hands leave on it as it runs back through them, N·m·s/rad: an estimate. | none |
| `DRY`, `leaf.rs` | `0.5` | Rusty or painted leaves' friction on each other: an estimate, dry steel's. | more: `leaf::tests::a_stacks_rate_stress_and_loop`; less: `leaf::tests::a_stacks_rate_stress_and_loop` |
| `GREASED`, `leaf.rs` | `0.12` | Greased or plastic-shod leaves': an estimate, oiled steel's. | none |
| `TURNS`, `leaf.rs` | `1.5e-3` | How far the spring moves for its friction to turn by all but a third of its way, m: an estimate, a leaf's faces' own give. | none |
| `RINGS`, `leaf.rs` | `5e-3` | What its own steel and its eyes' bushes damp it by, over its rate, s: an estimate, 3 % of critical for a truck's bounce at 2 Hz. | none |
| `BOUND`, `spring.rs` | `30.0` | How much stiffer a coil's wire lying on the next one is than the coil: an estimate, stiff enough to stop it. | less: `spring::tests::a_coils_rate_and_its_binding` |
| `WARMS`, `stay.rs` | `0.055` | How much faster its gas creeps out for each kelvin, 1/K: twice as fast for 13 K, as gases go through rubber (an estimate of the class). | none |
| `RUBS`, `stay.rs` | `0.06` | What its seal rubs, a share of its force, and by how much more for each kelvin under room warmth; and how much more it takes to move it once it has stood (estimates). | none |
| `CREEPS`, `steel.rs` | `0.036` | What a spring at its yield creeps by in each tenfold of time, of its travel: an estimate. | more: `steel::tests::a_coil_sags_a_few_per_cent_in_ten_years` |
| `HOLDS`, `steer/pump.rs` | `(1.65e6, 1_800.0)` | The oil's heat, J/m³K, and its iron's, J/K, and what they give the air round them, W/K (**estimates**). | none |
| `LINES`, `steer.rs` | `(4.0, 7.85e-5)` | A power steering's two lines from its valve to its cylinder, end to end, m, and the area of one, m²: 4 m of 10 mm, an estimate. | none |
| `LOSS`, `stop.rs` | `0.2` | The share of its push it loses to its own damping, at the rate it is struck at: an estimate for a foamed rubber. | none |

- `arm.rs`: Across the car it is pushed along its own front leg and holds [`ACROSS`] times that (an estimate: the tie rod beside it, which costs less, is to bend first).
- `stay.rs`: How fast it leaks is an **estimate**, a twentieth of its gas a year and as much again at the end of its travel's life. - **It sticks.** Its seal rubs, more in the cold, and more to break away once it has stood: that keeps up a lid that its gas no longer quite carries, until somebody touches it.
- `steel.rs`: How much is an estimate: 4 % of its travel in ten years for a car's coil at 0.56 of its yield, by the stress squared.
- `steer.rs`: How much a radian adds past its stops, N·m/rad: the splines' stiffness, fifty bars', an estimate that holds.
- `stop.rs`: One of `height` and `area` in foam of 500 kg/m³, whose cells' walls give at 2 MPa: an estimate for a spring aid.

## kn-terrain


- `weather/ground.rs`: A thawed top that freezes again does so as fast as a 4 cm crust would thicken, the mean of the first night's, and no crust is kept over thawed soil: an estimate.

## kn-terrain-soil

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `STARTS`, `state/stick.rs` | `0.35` | Where a cohesive soil starts to cling, where it clings the most, and what share of that is left when it is saturated and slides on its own water (`terrain.md` §3.6: a peak near 0.75, a slurry at 1; the ends are estimates). | less: `state::tests::clay_sticks_to_steel_as_its_water_has_it` |

- `grit.rs`: Gravel's 0.9 and loam's 0.15 are the design's (WR-09); the rest stand between them by their sand, and are estimates: no measured abrasiveness of these eight kinds is in hand.
- `state/freeze.rs`: They were near saturated; what less ice holds is taken in proportion to the saturation, an estimate.
- `state/proctor.rs`: The plates were pressed into sand; that loam and clay go as far is this design's estimate.

## kn-terrain-tool

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `THROWN`, `cutterbar.rs` | `0.55` | How much of the knives' speed the crop leaves with (an estimate that gives a 3.2 m bar its makers' 40 kW). | more: `cutterbar::tests::it_cuts_and_takes_what_its_makers_say`; less: `cutterbar::tests::it_cuts_and_takes_what_its_makers_say` |
| `CHURNS`, `cutterbar.rs` | `1_200.0` | What a disc and its gears churn at 3,000 rpm, W (an estimate: a quarter of a bar's power is taken with nothing to cut). | none |
| `THREE_METRES`, `harrow.rs` | `Self { count: 12, tines: 2, radius: Meters::new(0.12), thick: Meters::new(0.016) }` | A 3 m harrow's: Eng.* 50, 2019, for the radius; the knife's thickness is an estimate from makers' 15 to 18 mm). | more: `harrow::tests::it_takes_what_a_measured_one_takes`; less: `harrow::tests::it_takes_what_a_measured_one_takes` |

- `cutterbar.rs`: The catalogue's 3.2 m bar: eight discs, their knives 96 × 48 × 4 mm of boron steel, which takes some 40 J a square centimetre broken across (an estimate of its Charpy energy at 48 HRC).
- `cutterbar.rs`: Dulls its knives by what `area`, m², of grass did to each: a hectare or two a disc takes the edge off (an estimate).
- `root.rs`: Held to thicker roots, which nobody has pulled so, this is an estimate; root wood of 20 to 39 MPa in compression (Stokes 1995) leaves room for it.

## kn-tree

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `MIXED`, `felling.rs` | `1.0 / (4.0 / 7.0 + 3.0 / 7.0 / 3.5)` | What a split takes with one half alone loaded, over what it takes pulled straight apart: four sevenths of the work pull it apart and three sevenths shear it (J. Williams, "On the calculation of energy release rates for cracked laminates", *International Journal of Fracture* 36, 1988), and shearing takes some 3.5 times as much (an estimate). | more: `felling::tests::a_deep_notch_or_a_strap_keeps_it_whole` |
| `DRIVES`, `felling.rs` | `0.5` | The share of a blow's energy that drives a plastic wedge on (an estimate), and its friction on green wood (C. | less: `felling::tests::a_tree_that_leans_back_needs_a_wedge` |
| `FORESTER`, `saw.rs` | `Self { power: Watts::new(3_000.0), speed: MetersPerSecond::new(20.0), kerf: …` | A forester's saw of some 70 cm³ (estimates: | more: `saw::tests::a_cut_takes_the_wood_s_energy`; less: `saw::tests::a_cut_takes_the_wood_s_energy` |

- `laterals.rs`: **How wide they are:** together as wide at the stump as the stem is, `Σ d² = D²` (the pipe model), eight of them (an estimate), tapering evenly to nothing.
- `species.rs`: Spruce takes pine's, an estimate.
- `species.rs`: The crown's widest over the stem's width at breast height: forest trees' crowns are some 14 times it on conifers and 18 on broadleaves (estimates), and an oak grown in the open's more.

## kn-tyre

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `SEATS`, `gas/bead.rs` | `Pascals::new(100e3)` | The gauge pressure that pushes a loose bead home (an estimate: fitters see car and truck beads pop on between some 0.7 and 1.7 bar, and may not go past 2.75). | none |
| `HARD`, `gas/cut.rs` | `60e6` | What cut rubber on its cords bears before an edge, Pa: three times the 20 MPa that filled natural rubber tears at, as a hardness is to a strength (an estimate). | more: `gas::cut::tests::a_split_rock_cuts_what_a_kerb_only_scuffs` |
| `STRETCHED`, `gas/cut.rs` | `0.12` | How far a sidewall is stretched at its placard pressure (an estimate: its cords give little, the rubber between them the most of it). | more: `gas::cut::tests::a_long_slit_runs`; less: `gas::cut::tests::a_long_slit_runs` |
| `SPLIT`, `gas/cut.rs` | `Self { round: Meters::new(0.0005), half: 0.7 }` | A freshly split rock's or a broken slab's: some 70°, rounded to half a millimetre (an estimate). | more: `gas::cut::tests::a_split_rock_cuts_what_a_kerb_only_scuffs`; less: `gas::cut::tests::a_split_rock_cuts_what_a_kerb_only_scuffs` |
| `WETS`, `road.rs` | `0.000_05` | The water that makes ice as slippery as it gets, m (an estimate). | none |
| `MUD`, `road.rs` | `[0.62, 0.36]` | What a new and a bald tyre keep on wet mud of a dry road's grip (Lambourn and Viner 2006: 0.48 and 0.28 of 0.78), and either on dry mud (an estimate). | more: `road::tests::mud_takes_over_a_third_of_a_new_tyres_grip_and_most_of_a_bald_ones`; less: `road::tests::mud_takes_over_a_third_of_a_new_tyres_grip_and_most_of_a_bald_ones` |
| `RUBBING`, `soft/mud.rs` | `30.0` | Turns on hard ground in which all but `1/e` of it is rubbed out (an estimate: | none |

- `gas/burst.rs`: **Estimates**: a straight fall between the two, and other classes at a car tyre's six times.
- `gas/cut.rs`: Only `N`, `σ` and the geometry are measured things; the rest are marked estimates.
- `gas/cut.rs`: Its thickness is its class's (estimates from sectioned tyres), its bulge a half circle over its height.
- `gas/runflat.rs`: That life is taken at the 125 °C they come to here and halved for each 10 K more, the usual rule for rubber ageing (an estimate): slower lasts longer, and fast or overloaded it is over in minutes.
- `relax/turn.rs`: It and the torsional carcass's `k_t = (k_cx b² + k_cy (2a)²) / 12`, the two springs spread over the patch, are estimates to verify against measured turn-slip data (`docs/decisions.md` §168).
- `road.rs`: The wet end is taken as that lowest value, 0.054, reached under 0.05 mm of water; the thickness is an estimate, more than the roughness of a frozen film.
- `road.rs`: Dry mud was not tried; a tenth less than the dry road's is an estimate.
- `size/generate.rs`: It is a bias-ply tyre's figure carried to the radials of the class by its ratio, an estimate (`docs/decisions.md` §388).
- `size/generate.rs`: An earthmover's: the same ratio, its carcass being the same soft, lugged kind, an estimate too: no source gives one, and with none a loader, which has no springs but its tyres, rocks for ever (§1052).
- `size/generate.rs`: Whether the rated load is the standard's (from a load index or the TRA excerpt), or estimated.
- `size/generate.rs`: The lugs' share of the tread is the net-to-gross ratio of an 18.4R42's (US patent 5,901,765, 1999); other classes' are estimates.
- `size/generate.rs`: Estimated: the load at a fifth of the section height's deflection, 0.21 h at the placard.
- `thermal/window.rs`: The window is that bell in temperature, read at `T_eff = 0.7 T_s + 0.3 T_c`: ```text λ_T = 1 T_low ≤ T ≤ T_high λ_T = λ_min + (1 − λ_min) exp(−((T − T_edge) / w)²) outside, T_edge the nearer edge ``` The windows are the design's; the floor `λ_min` and width `w` are §172's estimates.

## kn-water-surface

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `WINNOWS`, `riprap.rs` | `0.3` | How much of itself an apron with no filter loses over the time the bare hole takes: an estimate. | none |

- `riprap.rs`: Which way it goes is the rule's; how fast is an estimate here, each way taking the apron apart over the time the bare hole would have taken to form.
- `riprap.rs`: That share is an estimate.
- `scour.rs`: Theirs is for clear water; past `V_c` it is read at `V_c` (an estimate: a moving bed digs faster, and takes some of the hole back). - **Driftwood** that lodges at the nose makes the pier as wide as [`Raft::widens`] has it, and drags at it.

## kn-wear

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `ROCKS`, `bearing.rs` | `[0.1e-3, 0.6e-3]` | How far a bearing whose raceways spall can be rocked, m, with its first spall and with its last (`damage-wear-wear-faults.md` §2.4's 0.1 to 0.6 mm: estimates). | none |
| `SMOOTHS`, `bearing.rs` | `5.0e-6` | The deepest crater rolling still smooths over, m: a few times an oil film's thickness (an estimate). | none |
| `WET`, `brake.rs` | `0.5` | The share of its dry friction a pad gives with water on its face. A car's brakes, wet through, may ask a driver for about twice the pedal before they have recovered (FMVSS 105 §5.1.5's 45 lb over a dry stop's); an estimate from that. | more: `tests::a_soaked_pad_dries_out_within_five_stops`; less: `tests::a_soaked_pad_dries_out_within_five_stops` |
| `RUBS`, `bush.rs` | `(0.1, 0.3)` | A plain bush's coefficient of friction freshly greased and dry (**estimates** in the usual ranges, 0.08 to 0.12 and 0.2 to 0.4, for hard steel or bronze under some megapascals). | none |
| `RUBBED`, `hose.rs` | `[1e-12, 1e-13]` | What rubbing on an edge takes off each, m³/(N·m): rubber on steel, a five-hundredth of what the abrasion drum takes from a cover (ISO 4649, some 200 mm³ in 40 m under 10 N), and dry steel on steel (Rabinowicz's mild wear): both estimates. | more: `tests::fluids::a_hose_that_rubs_wears_to_its_braid_and_then_bursts`; less: `tests::fluids::a_hose_that_rubs_wears_to_its_braid_and_then_bursts` |
| `BOILS`, `oil.rs` | `373.15` | Where water leaves hot oil, in kelvin, and the kelvin-seconds past it that take it down e-fold (an estimate: at 110 °C a sump is dry in half an hour). | none |
| `LIGHT`, `oil.rs` | `(333.15, 5.4e4)` | Where petrol leaves oil, K, and the kelvin-seconds past it that take it down e-fold (an estimate: half an hour at 90 °C). | more: `tests::fuel_thins_oil_by_the_blending_index` |
| `BREAKS`, `slew.rs` | `4.0e3` | How many slews over the condemning play break one bolt (an estimate: the ring works and the bolts fatigue). | none |
| `FLUNG`, `universal.rs` | `18_000.0 * 56.5` | How long a torn joint's grease lasts at 540 rpm, s: two thirds of it gone in five hours (an estimate), as many turns at any speed. | none |

- `bush.rs`: A car's lower arm's: a 27 mm ball with 0.05 mm of play, wearing 5 × 10⁻¹⁶ m²/N greased, a lip 0.8 mm over it and 25 kN to pull it out (estimates of its class).
- `clutch.rs`: A single-plate organic clutch: μ 0.30 fading from 250 °C to 0.15 (**estimate**: organics lose about half), k = 1 × 10⁻¹⁴ m³/(N·m), glazing past 320 °C, 1.5 mm of facing over the rivets (**estimate**), a diaphragm cover with 1.5 mm of wear margin.
- `dirt.rs`: So sharp dust is thousands of times as harmful as the fines it is ground to on its way through a pump, half of it here at each pass (an **estimate**).
- `dirt.rs`: A pump running wholly on them is taken to double its gap in ten hours at its pressure (an **estimate**; makers say only "hours").
- `disc.rs`: Past the iron's tensile strength the skin cracks, and what it strained beyond stays in it: the wet place stands proud of the rest by that share of the disc's thickness (this crate's estimate), a disc thickness variation once round.
- `disc.rs`: **Left out in the rain** its bare iron flash-rusts, a film that grows as `15 µm (1 − e^(−t / 12 h))` while it is wet (this crate's estimate from discs brown after a night), and the pads scrape it off in the next few stops, gripping a little harder on it while it lasts.
- `lot.rs`: A lot with no seed has every part last its rated life, for test benches and checks. - **Rolling bearings** spread by Weibull's law of slope 1.5, their rating the life 90 % outlast (the law behind ISO 281:2007's life factor `a₁`): half last 3.5 times it. - **Welds** spread by `log₁₀ N` with a standard deviation of 0.2, their design curve two of them under the mean (DNV-RP-C203's rule): the middle one lasts 2.5 times …
- `mount.rs`: By its end the rubber stands 20 degrees harder (an estimate), and its stiffness goes with Gent's modulus of its hardness (*Rubber Chem.
- `oil_discs.rs`: The limits are **estimates** of the class: axle oil thins and ages quickly past 120 °C, and the faces keep their friction to 200 °C, lose half of it by 350, and, once past 300, glaze and stay at 70 %, as [`crate::Clutch`]'s do.
- `slew.rs`: The wear itself is an estimate of the class, in Archard's shape: the play and the lash grow with the share of its rated moment it carries and the angle it is turned through, so a crane that works near its chart wears its ring in a few thousand hours and one that lifts little hardly wears it at all.

## kn-weather


- `world/broken.rs`: Stull, *An Introduction to Boundary Layer Meteorology*, 1988, §11.2), and wider the higher the deck: 2 to 6 km, 4 to 12 and 8 to 24, estimates.
- `world/broken.rs`: They go with the wind of their deck, taken as the surface wind over the map's middle times 1.8 (the share of the wind aloft that open land leaves at 10 m, 0.55) for the low deck, and 2.5 and 4 for those over it, estimates.
- `world/bursts.rs`: The spread, one burst in forty twice the median, is an estimate, and so is the energy the median stands for.
- `world/bursts.rs`: The shaft's rate is an estimate.

## kn-weather-lightning

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `HULL`, `craft.rs` | `Self { thick: Meters::new(8.0e-3), strength: 12.0e6, gone: 3.0e9 }` | A small boat's 8 mm. 3 GJ/m³ is an estimate from polyester's few MJ/kg, at a third of 1,600 kg/m³ resin, with the glass heated beside it. | more: `craft::tests::a_square_foot_earths_a_boat_at_sea_and_not_on_a_lake`; less: `craft::tests::a_square_foot_earths_a_boat_at_sea_and_not_on_a_lake` |
| `WIDE`, `timber.rs` | `0.03` | How wide the channel is taken to be through the sapwood, m: an estimate. | less: `timber::tests::a_weak_flash_only_scars_and_oak_holds_where_spruce_splits` |
| `WET`, `timber.rs` | `0.1` | The share of the current that gets inside a trunk wet with rain: an estimate. | none |
| `DRY`, `timber.rs` | `0.45` | The share that gets inside a dry one: an estimate, set at the field's own threshold. | more: `timber::tests::a_weak_flash_only_scars_and_oak_holds_where_spruce_splits` |
| `VENTS`, `timber.rs` | `0.045` | The share of the steam's work that stays shut in the wood: calibrated to Li & Li's rows, an estimate. | more: `timber::tests::the_laboratory_board_pits_when_it_is_drier_and_splits_when_it_is_wetter`; less: `timber::tests::the_laboratory_board_pits_when_it_is_drier_and_splits_when_it_is_wetter` |
| `IGNITES`, `timber.rs` | `20.0` | The charge that leaves dried wood burning, C: an estimate inside the laboratory band. | more: `timber::tests::a_flash_that_goes_on_flowing_leaves_the_dried_wood_burning`; less: `timber::tests::a_flash_that_goes_on_flowing_leaves_the_dried_wood_burning` |

- `harm.rs`: 100 µC, the charge of one pulse of a police stun gun, is taken as enough: an estimate.
- `timber.rs`: The shares here, a tenth of the current inside a wet trunk and nearly half inside a dry one, are estimates: the mechanism is the one the arborists and the lightning literature give, but nobody has measured the division on a standing tree.
- `timber.rs`: Their energy per unit length works out at a channel resistance near 0.1 Ω/mm through a board some 20 mm square, so 0.04 Ω·m for a channel of that section; the channel is taken to be 30 mm wide in the sapwood, an estimate.
- `timber.rs`: A charge of 20 C is taken as enough here, where the channel's wood has been dried: an estimate inside that band.

## kn-weather-radiation

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `RING`, `clear.rs` | `10.4` | The air mass past which the bright ring round a low sun is held at what it adds there, that of a sun 5° up. The term that adds it, exp(0.01 m^1.8), outgrows the air's own dimming lower down, and in clear air would double the light in the last minutes before sunset (an estimate; so held, in ordinary air the light of a sun 3° to 5° up is what Kasten & Czeplak (1980) measured, within 12 W/m²). | not moved yet |

- `clear.rs`: The haze over temperate farmland (the aerosol's optical depth at 550 nm) at `season`, from −1 in midwinter to 1 in midsummer: 0.08 to 0.2 (estimates, for what Europe's sun photometers give).

## kn-weather-surface

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `MODULUS`, `bearing.rs` | `7.0e9` | Ice's modulus as a sheet bends in seconds, an estimate between a crystal's 9 GPa and a slow bend's 4, and its Poisson's ratio. | more: `bearing::tests::it_sags_and_bends_as_a_plate_on_water`, `creep::tests::golds_driving_load_keeps_its_freeboard_for_the_two_hours_allowed`; less: `bearing::tests::it_sags_and_bends_as_a_plate_on_water`, `creep::tests::golds_driving_load_keeps_its_freeboard_for_the_two_hours_allowed` |
| `OPENEST`, `drift.rs` | `[0.4, 0.5]` | How open a fence is at its best, and what a solid one loses of that store: it makes a shorter, steeper drift with a scour behind it (an estimate; the guide gives the best openness, not the loss). | more: `drift::tests::a_fence_traps_the_drift_the_highway_guide_measured`; less: `drift::tests::a_fence_traps_the_drift_the_highway_guide_measured`, `drift::tests::a_full_drift_lets_the_rest_blow_on` |
| `TOP`, `lake.rs` | `1.0` | How deep the top goes that cools on past 4 °C, m: an estimate; wind stirs it deeper on a big lake than on a pond. | none |
| `TAKES`, `lake.rs` | `[0.6, 0.3]` | The share of sunlight that bare ice, and snow, take in: an estimate for clear ice, and old snow's. | none |
| `FLOATS`, `lying.rs` | `0.1` | The water under it that floats it, and the most that stays there, kg/m² (estimates: a tenth and three tenths of a millimetre). | more: `lying::tests::a_warm_roof_floats_it_in_eleven_minutes`; less: `lying::tests::a_warm_roof_floats_it_in_eleven_minutes` |
| `LAYER`, `slab.rs` | `0.02` | How thick the layer that would go is taken to be, m: a typical weak layer, and an estimate. | none |

- `bearing.rs`: The peak's shape here is that of a damped oscillator, 2.5 high: an estimate.
- `bearing.rs`: The weight of the pool lying over it round the `n`th of `loads`, once it has sagged that far: the pool is taken for a paraboloid as deep as the sag is past the freeboard and as wide as the sag reaches it, which is an estimate.
- `creep.rs`: That fit takes a sheet's flooding and its breaking to grow alike with time, which is an estimate. - **It floods.** Once the sheet has sagged by its freeboard, the water stands level with its top and comes up through its cracks and any hole.
- `drift.rs`: The shape taken here, `1.1 H (1 − x/33H)³`, is an estimate fitted to that depth and reach, and its area comes to 9.1 H² a metre of fence, near the 8.5 usually quoted.
- `drift.rs`: How deep the drift lies `back` behind it, as it stands: the shape is kept and the whole of it grows as it fills, which is an estimate.
- `film.rs`: Ice fills the texture from its floor up, so what is left of the texture over it holds less water: ice as deep as the texture is a smooth sheet that all its water stands on, down to the 0.05 mm that a smooth face keeps (an estimate: the texture depth of a polished one).

## kn-weather-synoptic

| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |
|---|---|---|---|
| `CAPPED`, `grid/air.rs` | `1.0` | The hills' own rain that stands under a whole sky of cloud, mm/h: an estimate, a warm front's drizzle. | none |
| `SEA_FOG`, `grid/air.rs` | `3.0e-4` | The most water a sea fog holds, kg/m³ (I. 0.02 to 0.3 g/m³), and how far inland the last of it reaches, m (an estimate: a haar lies over the shore's few kilometres). | none |

- `breeze.rs`: The strength for each kelvin and the wind that drowns it are estimates that give Simpson's range over this climate's summer days.
- `pool.rs`: How much of either it takes is an estimate: none is left under a whole sky of cloud, or in 6 m/s over the open land about; and the wind in a full pool is a fifth of theirs.
- `tower.rs`: The towers in a sky of cumulus (`weather-synoptic.md` §3.2's convective channel): where the air's convective energy lifts part of the low deck far over the rest, to a cumulus congestus of a few kilometres or a thunderstorm's cumulonimbus up to the tropopause. - **Its top** goes up with the energy: 2 km, the low deck's own, at none, 6 km at 400 J/kg, where thunder begins, and 12 at 2,400 and over, the mid-latitudes' …
