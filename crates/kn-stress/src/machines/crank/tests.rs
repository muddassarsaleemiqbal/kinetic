//! Bench 5's crank rig against ST-02, DC-06 and DC-07: SAE J537's crank at −18 °C, and the run-down times at
//! constant current against Peukert's law, warm and cold, at the lab's time-warped steps.

use super::{CCA, CHARGERS, CRANK_SECONDS, CrankRig, Lid, Load, RATES};

/// ST-02 on the rig: a full battery at −18 °C holds SAE J537's 7.2 V, short of it by 0.1 V at most, after 30 s at 760 A, having delivered 760 × 30
/// s and warmed some kelvins by its own heat, as the rated battery does (the rig's bath takes some of that heat, which leaves it that
/// little stiffer than the rating's own battery); then the load
/// drops away and it recovers above 12 V.
#[test]
fn the_rig_cranks_to_its_rating() {
    let Some(mut rig) = CrankRig::new(-18.0) else { panic!("battery") };
    rig.set_load(Load::Crank);
    rig.run(CRANK_SECONDS, 1.0 / 240.0);
    let warmed = rig.battery().temperatures().iter().copied().fold(f64::NEG_INFINITY, f64::max) - 255.15;
    let r = rig.reading();
    let thirty = r.at_thirty.unwrap_or(f64::NAN);
    assert!((7.1..7.2).contains(&thirty), "30 s at {CCA} A: {thirty} V");
    assert!((2.0..8.0).contains(&warmed), "warmed {warmed} K");
    assert!((r.delivered - CCA * CRANK_SECONDS / 3600.0).abs() < 1e-9, "{} Ah", r.delivered);
    rig.run(10.0, 1.0 / 240.0);
    let rested = rig.reading();
    assert!(rested.amps == 0.0 && rested.volts > 12.0, "after the crank {} A, {} V", rested.amps, rested.volts);
    println!("crank rig: {thirty:.3} V at 30 s, warmed {warmed:.1} K, {:.3} V 10 s after", rested.volts);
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

/// The battery ill-used. On an alternator for a month it is full and has lost a twenty-fifth of its water; on a stuck regulator
/// two months boil it below its plates, and topped up they work again. Run flat and left two months it has lost a third of its plates
/// for good and no longer cranks to its rating; run flat and put in the cold bath, it freezes, cracks and is dead.
#[test]
fn a_battery_is_ruined_three_ways() {
    let [right, stuck] = CHARGERS;
    let fresh = || CrankRig::new(25.0).unwrap();
    let mut rig = fresh();
    rig.set_load(Load::Charge(right));
    rig.month();
    let kept = rig.condition();
    assert!(
        (0.95..0.97).contains(&kept.water) && kept.sulphate <= 0.0 && rig.state().0 > 0.99,
        "{kept:?} at {:?}",
        rig.state()
    );
    let mut rig = fresh();
    rig.set_load(Load::Charge(stuck));
    rig.month();
    rig.month();
    let boiled = rig.condition();
    assert!(boiled.active() < 0.5, "{boiled:?}");
    rig.top_up();
    assert!(rig.condition().active() > 0.99);
    let flat = |rig: &mut CrankRig| {
        rig.set_load(Load::Draw(RATES[0]));
        rig.run(24.0 * 3_600.0, 1.0);
        rig.set_load(Load::Rest);
    };
    let mut rig = fresh();
    flat(&mut rig);
    rig.month();
    rig.month();
    let stood = rig.condition();
    rig.set_load(Load::Charge(right));
    rig.run(48.0 * 3_600.0, 1.0);
    rig.bathe(-18.0);
    rig.set_load(Load::Rest);
    rig.run(3_600.0, 1.0);
    rig.set_load(Load::Crank);
    rig.run(CRANK_SECONDS, 0.1);
    let thirty = rig.reading().at_thirty.unwrap();
    println!("on 14.4 V {kept:?}; on 16 V {boiled:?}; left flat {stood:?}, then {thirty:.2} V at 30 s of its crank");
    assert!((0.2..0.5).contains(&stood.sulphate) && thirty < 6.5, "{stood:?}, {thirty} V");
    let mut rig = fresh();
    flat(&mut rig);
    rig.bathe(-18.0);
    rig.run(3_600.0, 1.0);
    assert!(rig.state().1 && rig.condition().cracked, "{:?} at {:?}", rig.condition(), rig.state());
    rig.bathe(25.0);
    rig.run(6.0 * 3_600.0, 1.0);
    rig.set_load(Load::Crank);
    rig.run(1.0, 0.1);
    assert!(!rig.state().1 && rig.reading().volts < 1.0, "{:?}", rig.reading());
}

/// Hydrogen in a battery box. On a stuck regulator's 16 V a full battery gasses litres an hour: under a taped lid the air lights
/// within the hour, and a clamp pulled off bursts the box and, down its vent caps, the battery. Vents keep it well under
/// 4 %, and so does no lid. On an alternator's 14.4 V each cell gives `0.42 L/Ah × 0.12 A`, 0.3 L/h in all, and the taped box's
/// 12 L still light in an hour and a half.
#[test]
fn a_gassing_battery_bursts_its_shut_box() {
    let [right, stuck] = CHARGERS;
    let on = |lid: Lid, volts: f64| {
        let mut rig = CrankRig::new(25.0).unwrap();
        rig.cover(lid);
        rig.set_load(Load::Charge(volts));
        rig
    };
    let fills = |rig: &mut CrankRig| {
        let mut t = 0.0;
        while !rig.housing().hydrogen().1 && t < 48.0 * 3_600.0 {
            rig.run(60.0, 1.0);
            t += 60.0;
        }
        t / 3_600.0
    };
    let mut rig = on(Lid::Shut, stuck);
    assert!(!rig.spark(), "clean air does not light");
    let hours = fills(&mut rig);
    println!("16 V, taped: 4 % in {hours:.2} h at {:.1} L/h", rig.housing().gassing());
    assert!((0.05..1.0).contains(&hours));
    rig.run(3_600.0, 1.0);
    let share = rig.housing().hydrogen().0;
    assert!(rig.spark());
    let blast = rig.housing().blast().unwrap();
    println!("lit at {:.0} %: {blast:?}", 100.0 * share);
    assert!(blast.burst && rig.housing().lid() == Lid::Off && rig.condition().cracked);
    let slow = fills(&mut on(Lid::Shut, right));
    println!("14.4 V, taped: 4 % in {slow:.1} h");
    assert!((1.0..3.0).contains(&slow));
    for lid in [Lid::Vented, Lid::Off] {
        let mut rig = on(lid, stuck);
        rig.run(6.0 * 3_600.0, 1.0);
        let share = rig.housing().hydrogen().0;
        println!("16 V, {lid:?}: {:.2} %", 100.0 * share);
        assert!(share < 0.02 && !rig.spark() && !rig.condition().cracked);
    }
}
