//! Bench 5's crank rig against ST-02, DC-06 and DC-07: SAE J537's crank at −18 °C, and the run-down times at
//! constant current against Peukert's law, warm and cold, at the lab's time-warped steps.

use super::{CCA, CRANK_SECONDS, CrankRig, Load, RATES};

/// ST-02 on the rig: a full battery at −18 °C holds SAE J537's 7.2 V after 30 s at 760 A, having delivered 760 × 30
/// s; then the load drops away and it recovers above 12 V. Its own heat warms it through the crank (the bath cannot
/// hold it), so it holds more than the rating; held at −18 °C throughout (an infinite heat capacity), it holds 7.2 V to
/// 0.01 V, the isothermal fit's (`kn-storage`'s own test, §183).
#[test]
fn the_rig_cranks_to_its_rating() {
    let crank = |isothermal: bool| {
        let Some(mut rig) = CrankRig::new(-18.0) else { panic!("battery") };
        if isothermal {
            rig.battery.thermal_mut().heat_capacity = kn_units::JoulesPerKelvin::new(1e15);
        }
        rig.set_load(Load::Crank);
        rig.run(CRANK_SECONDS, 1.0 / 240.0);
        let warmed = rig.battery().temperatures().iter().copied().fold(f64::NEG_INFINITY, f64::max) - 255.15;
        (rig, warmed)
    };
    let (held, _) = crank(true);
    let isothermal = held.reading().at_thirty.unwrap_or(f64::NAN);
    assert!((isothermal - 7.2).abs() < 0.01, "held at −18 °C, 30 s at {CCA} A: {isothermal} V");
    let (mut rig, warmed) = crank(false);
    let r = rig.reading();
    let thirty = r.at_thirty.unwrap_or(f64::NAN);
    assert!(thirty > 7.2 && warmed > 0.0, "30 s at {CCA} A: {thirty} V, warmed {warmed} K");
    assert!((r.delivered - CCA * CRANK_SECONDS / 3600.0).abs() < 1e-9, "{} Ah", r.delivered);
    rig.run(10.0, 1.0 / 240.0);
    let rested = rig.reading();
    assert!(rested.amps == 0.0 && rested.volts > 12.0, "after the crank {} A, {} V", rested.amps, rested.volts);
    println!(
        "crank rig: {thirty:.3} V at 30 s warmed {warmed:.1} K by its own heat ({isothermal:.3} V held at −18 °C), \
         {:.3} V 10 s after",
        rested.volts
    );
}

/// DC-06 on the rig: from full at 25 °C, C/20, C/5 and C/1 run Peukert's time at exponent 1.25 to 1 %, at a
/// time-warped step of 0.5 s (the step `kn-storage` checks its own wells at); 3C runs past it, as the wells' fit
/// holds its last exchange rate above the current where the available well alone outlasts Peukert (`Kibam::fit`).
/// DC-07: at −18 °C the 20-hour rate runs the cold table's share of it, 5 % (the table's own tolerance).
#[test]
fn the_rig_runs_peukerts_time_warm_and_cold() {
    for rate in RATES {
        let Some(mut rig) = CrankRig::new(25.0) else { panic!("battery") };
        rig.set_load(Load::Draw(rate));
        rig.run(30.0 * 3600.0, 0.5);
        let r = rig.reading();
        let (got, want) = (r.spent.unwrap_or(f64::NAN), rig.peukert(rate));
        if rate > 90.0 {
            assert!(got > want, "{rate} A: spent at {got} s, Peukert {want} s");
        } else {
            assert!((got - want).abs() / want < 0.01, "{rate} A: spent at {got} s, Peukert {want} s");
        }
        println!("{rate:.1} A at 25 °C: {:.3} h (Peukert {:.3} h), {:.1} Ah", got / 3600.0, want / 3600.0, r.delivered);
    }
    let Some(mut cold) = CrankRig::new(-18.0) else { panic!("battery") };
    let rate = RATES[0];
    cold.set_load(Load::Draw(rate));
    cold.run(30.0 * 3600.0, 2.0);
    let got = cold.reading().spent.unwrap_or(f64::NAN);
    let share = got / (20.0 * 3600.0);
    assert!((share - 0.525).abs() / 0.525 < 0.05, "−18 °C at C/20: {share} of 20 h");
    println!("{rate:.1} A at −18 °C: {:.2} h ({:.3} of 20 h)", got / 3600.0, share);
}
