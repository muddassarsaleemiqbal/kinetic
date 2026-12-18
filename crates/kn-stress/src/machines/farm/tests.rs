//! The genset farm against MECH-06, AC-09 and EM-04 through the coupling.

use super::*;

/// One set takes a block load from no load to `to` at 5 s; returns the frequency's dip (%), its recovery into ±2 %
/// (s), the voltage's dip (per unit) and the last reading.
fn block(to: f64) -> (f64, f64, f64, FarmReading) {
    let mut farm = Farm::single().unwrap();
    farm.run(5.0);
    farm.set_load(to);
    let (mut dip, mut vdip, mut outside) = (0.0_f64, 0.0_f64, 5.0);
    while farm.reading().time < 15.0 {
        farm.step();
        let r = farm.reading();
        dip = dip.min(r.hertz / 50.0 - 1.0);
        vdip = vdip.min(r.volts - 1.0);
        if (r.hertz / 50.0 - 1.0).abs() > 0.02 {
            outside = r.time;
        }
    }
    (100.0 * dip, outside - 5.0, vdip, farm.reading())
}

/// MECH-06 through the coupling: the isochronous set with its real alternator and AVR on `kn-net-ac` takes 0 → 40 %
/// and 0 → 60 % blocks (0.8 PF) inside ISO 8528-5's G2 (frequency dip within 10 %, back inside ±2 % within 5 s; the
/// stand-in load's figures were −4.4 % / 0.22 s and −7.7 % / 0.75 s, §244), settles inside ±1.5 %, and its AVR brings
/// the voltage back within 1 %.
#[test]
fn mech06_block_loads_through_the_alternator_stay_inside_g2() {
    for to in [0.4, 0.6] {
        let (dip, recovery, vdip, last) = block(to);
        println!(
            "0 → {:.0} %: frequency {dip:.2} %, into ±2 % in {recovery:.2} s; voltage dip {:.1} %; at 15 s {:.3} Hz, {:.4} pu",
            100.0 * to,
            100.0 * vdip,
            last.hertz,
            last.volts
        );
        assert!(dip > -10.0 && recovery < 5.0, "{dip} %, {recovery} s");
        assert!((last.hertz / 50.0 - 1.0).abs() < 0.015 && (last.volts - 1.0).abs() < 0.01);
    }
}

/// EM-04 and AC-09 through the coupling: with the first set carrying 60 % on the bus, the second is synchronised: the
/// synchroniser brings it within IEEE 1547's limits and closes its breaker without tripping it, and it takes load.
/// Over a load-share line the two then share within 5 % of each other and the bus returns to 50 Hz within 0.05 Hz.
#[test]
fn em04_a_second_set_synchronises_closes_and_shares_the_load() {
    let mut farm = Farm::pair().unwrap();
    farm.set_load(0.6);
    farm.run(3.0);
    farm.synchronise(1);
    let mut closed_at = None;
    let mut at_close = None;
    while farm.reading().time < 40.0 && closed_at.is_none() {
        farm.step();
        if let Some((_, r)) = farm.reading().scope
            && farm.synchronising().is_none()
        {
            closed_at = Some(farm.reading().time);
            at_close = Some(r);
        }
    }
    let r = at_close.expect("closes");
    println!(
        "closed at {:.2} s: {:.2}°, slip {:.3} Hz, voltage {:.2} %",
        closed_at.unwrap_or(0.0),
        r.angle.value().to_degrees(),
        r.slip.value(),
        100.0 * r.voltage
    );
    assert!(SyncCheck::IEEE_1547.permits(&r));
    farm.run(5.0);
    assert!(farm.sets().iter().all(|s| s.reading().closed), "a breaker tripped");
    let droop: Vec<f64> = farm.sets().iter().map(|s| s.reading().power).collect();
    println!("on droop: {droop:.0?} W at {:.3} Hz", farm.reading().hertz);
    assert!(droop.iter().all(|&p| p > 1e3), "both carry load: {droop:?}");
    farm.set_sharing(Sharing::Line);
    farm.run(30.0);
    let shared: Vec<f64> = farm.sets().iter().map(|s| s.reading().power).collect();
    println!("on the line: {shared:.0?} W at {:.3} Hz", farm.reading().hertz);
    let (a, b) = (shared[0], shared[1]);
    assert!((a / b - 1.0).abs() < 0.05, "{a} and {b} W");
    assert!((farm.reading().hertz - 50.0).abs() < 0.05);
}
