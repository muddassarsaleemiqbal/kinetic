//! Bench 3's e-axle: EM-05's machine through its real pack: the pack's terminal is the link's, its balance closes,
//! the machine runs MTPA into field weakening, regenerates into the pack, and trips with the pack disconnected.

use super::{Axle, Region, TOP};

/// Full accelerator from rest for 15 s: the pack's terminal voltage is the link's every step (to 1 µV) once its
/// contactors close; the machine works MTPA, then field weakening at its current limit, then maximum torque per volt;
/// the car passes 100 km/h; the pack's balance over each second closes to 1e-9 of its output, and it stays connected.
#[test]
fn full_throttle_runs_mtpa_into_field_weakening_off_the_pack() {
    let mut a = Axle::new().unwrap();
    a.run(0.5);
    assert!(a.reading().connected, "pre-charged");
    let v0 = a.reading().link;
    a.set_demand(1.0);
    let mut seen = Vec::new();
    let mut hundred = None;
    let mut sag = v0;
    while a.reading().time < 15.5 {
        a.step();
        let r = a.reading();
        let pack: f64 = a.pack().volts().iter().sum();
        assert!((pack - r.link).abs() < 1e-6, "{pack} V against the link's {}", r.link);
        if seen.last() != Some(&r.region) {
            seen.push(r.region);
        }
        if hundred.is_none() && r.kmh >= 100.0 {
            hundred = Some(r.time - 0.5);
        }
        sag = sag.min(r.link);
        let b = a.balance();
        assert!(b.unaccounted().value().abs() <= 1e-9 * b.output.value().max(1.0), "{b:?}");
    }
    let r = a.reading();
    println!(
        "e-axle: {seen:?}; 0-100 km/h in {:.2} s; at 15 s {:.0} rpm, {:.0} km/h, {:.0} N·m, {:.1} kW from the link; \
         link {v0:.1} V sagging to {sag:.1} V; pack balance {:?}",
        hundred.unwrap_or(f64::NAN),
        r.rpm,
        r.kmh,
        r.torque,
        r.dc_power / 1e3,
        a.balance()
    );
    assert_eq!(seen, [Region::Mtpa, Region::FieldWeakening, Region::Mtpv]);
    assert!(hundred.is_some() && r.rpm <= TOP + 50.0 && r.connected);
}

/// Braking from speed returns power to the pack: the link stands above the pack's EMF, the pack charges and its state
/// of charge rises. Then the pack is disconnected while braking: the link climbs to its 500 V trip within a step
/// (EM-05), the inverter stops, the torque is zero and nothing is NaN; the car coasts on.
#[test]
fn braking_charges_the_pack_and_trips_when_it_is_gone() {
    let mut a = Axle::new().unwrap();
    a.run(0.5);
    a.set_demand(1.0);
    a.run(8.0);
    a.set_demand(-0.6);
    a.run(0.5);
    let before = a.reading().charge;
    a.run(1.0);
    let r = a.reading();
    assert!(r.torque < 0.0 && r.dc_power < 0.0 && r.amps < 0.0, "{r:?}");
    assert!(r.charge.0 > before.0, "the pack charged: {:?} to {:?}", before, r.charge);
    a.disconnect();
    a.step();
    let r = a.reading();
    assert!(r.region == Region::Tripped && (r.link - 500.0).abs() < 1e-6, "{r:?}");
    let kmh = r.kmh;
    a.run(2.0);
    let r = a.reading();
    assert!(r.torque == 0.0 && r.amps == 0.0 && r.link.is_finite() && !r.connected, "{r:?}");
    assert!(r.kmh < kmh && r.kmh > 0.5 * kmh, "coasting: {kmh} to {} km/h", r.kmh);
}
