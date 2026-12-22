//! The Phase 1 cases that a test beside the code they check holds already, so the report can name every case of
//! `validation.md` §6.1. This module's own test looks each one up, so a test renamed or removed does not leave a case
//! that nothing holds.

/// A case held by a test in another crate.
#[derive(Clone, Copy, Debug)]
pub struct Elsewhere {
    /// Its number in `validation.md`.
    pub id: &'static str,
    /// The file the test is in, from the workspace's root.
    pub file: &'static str,
    /// The test.
    pub test: &'static str,
}

const fn held(id: &'static str, file: &'static str, test: &'static str) -> Elsewhere {
    Elsewhere { id, file, test }
}

/// Them all.
pub const ELSEWHERE: &[Elsewhere] = &[
    held("DC-06", "crates/kn-storage/src/lead_acid/tests.rs", "dc06_sag_and_peukert_runtime_at_c_over_2"),
    held("DC-07", "crates/kn-storage/src/lead_acid/tests.rs", "dc07_cold_capacity_and_deeper_sag"),
    held("DC-08", "crates/kn-net-dc/src/tests/machines.rs", "dc08_permanent_magnet_time_constant"),
    held("AC-04", "crates/kn-net-ac/src/motor_tests.rs", "ac04_dol_locked_rotor_breakdown_and_full_load"),
    held("AC-05", "crates/kn-net-ac/src/starter_tests.rs", "ac05_star_delta_starts_at_a_third_and_runs_at_full_load"),
    held("AC-06", "crates/kn-net-ac/src/starter_tests.rs", "ac06_soft_starter_holds_half_voltage_and_follows_its_ramp"),
    held("AC-07", "crates/kn-net-ac/src/starter_tests.rs", "ac07_vfd_at_25_hz_and_200_v"),
    held("AC-08", "crates/kn-electric-machine/src/synchronous/tests.rs", "ac08_the_steady_state_is_the_phasor_diagram"),
    held("AC-09", "crates/kn-electric-machine/src/synchronous/parallel_tests.rs", "ac09_droop_shares_by_its_lines"),
    held("AC-10", "crates/kn-net-ac/src/tests.rs", "bolted_faults_match_iec_60909_and_trip_the_breaker_at_once"),
    held("AC-12", "crates/kn-net-ac/src/earth_tests.rs", "ac_12_a_tn_s_earth_fault_trips_the_breaker_at_once"),
    held(
        "HYD-02",
        "crates/kn-net-fluid/src/tests/elements.rs",
        "a_hose_loses_hagen_poiseuille_laminar_and_haaland_turbulent",
    ),
    held(
        "HYD-04",
        "crates/kn-net-fluid/src/tests/hydraulic.rs",
        "a_cylinder_extends_at_q_over_a_and_the_relief_holds_at_the_stop",
    ),
    held("HYD-08", "crates/kn-net-fluid/src/tests/counterbalance.rs", "a_counterbalance_valve_opens_on_its_pilot"),
    held("HYD-09", "crates/kn-net-fluid/src/tests/hydraulic.rs", "a_starved_chamber_bottoms_out_above_vacuum"),
    held("PNE-02", "crates/kn-net-fluid/src/tests/gas.rs", "a_valve_passes_its_iso_6358_flows"),
    held("PNE-03", "crates/kn-net-fluid/src/tests/gas.rs", "a_hose_drops_its_compressible_pressure"),
    held("THM-04", "crates/kn-electric-machine/src/thermal_tests.rs", "thm04_winding_rise_at_rated_and_overload"),
    held("MECH-01", "crates/kn-physics/src/tests.rs", "pendulum_period_matches_two_pi_root_l_over_g"),
    held("MECH-02", "crates/kn-physics/src/tests.rs", "cantilever_root_stress_matches_mc_over_i"),
    held("MECH-03", "crates/kn-physics/src/tests.rs", "gear_train_holds_its_ratio_and_multiplies_torque"),
    held("MECH-04", "crates/kn-physics/src/tests/slopes.rs", "a_sliding_box_stops_at_v_squared_over_two_mu_g"),
];

#[cfg(test)]
mod tests {
    use super::ELSEWHERE;
    use std::path::Path;

    /// Every test named here is there, and between them and the cases here every number of `validation.md` §6.1's Phase
    /// 1a and 1b list is held once.
    #[test]
    fn every_phase_1_case_is_held_somewhere() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        for e in ELSEWHERE {
            let text = std::fs::read_to_string(root.join(e.file)).unwrap();
            assert!(text.contains(&format!("fn {}()", e.test)), "{}: {} has no {}", e.id, e.file, e.test);
        }
        let mut wanted: Vec<String> = Vec::new();
        for (domain, count) in [("DC", 13), ("AC", 15), ("HYD", 10), ("PNE", 6), ("THM", 4), ("MECH", 4)] {
            wanted.extend((1..=count).map(|n| format!("{domain}-{n:02}")));
        }
        for id in wanted {
            let held =
                ELSEWHERE.iter().filter(|e| e.id == id).count() + crate::cases::all().filter(|c| c.id == id).count();
            assert_eq!(held, 1, "{id}");
        }
    }
}
