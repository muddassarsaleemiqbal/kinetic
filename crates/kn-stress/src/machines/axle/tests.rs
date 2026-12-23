//! Bench 3's e-axle: EM-05's machine through its real pack: the pack's terminal is the link's, its balance closes,
//! the machine runs MTPA into field weakening, regenerates into the pack, and trips with the pack disconnected.

use kn_storage::pack::Fault;

use kn_electric_machine::drive::dc_link::{DcLink, Feed};
use kn_electric_machine::pmsm::{Foc, TractionDrive};
use kn_units::{Farads, NewtonMeters, Ohms, RadiansPerSecond, Seconds, Volts};

use super::super::specs::{EM05_IRON, em05, traction_inverter};
use super::{Axle, DT, Gates, PI, Region, TOP, TOWED};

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
/// (EM-05), the inverter stops, only its iron's few newton metres are left and nothing is NaN; the car coasts on.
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
    assert!(r.torque <= 0.0 && r.torque > -4.0 && r.amps == 0.0 && r.link.is_finite() && !r.connected, "{r:?}");
    assert!(r.kmh < kmh && r.kmh > 0.5 * kmh, "coasting: {kmh} to {} km/h", r.kmh);
}

/// The car towed at 110 km/h with its inverter off: its magnets charge the pack through the diodes and the rope pulls against
/// it, its pull the road's load and the machine's braking within 1 %. Unplugged, the diodes have only the link to charge: the
/// braking goes and the link stands over 400 V on a car that is off. Shorted, it brakes little at speed and hardest at a walk,
/// where it stops the car.
#[test]
fn a_towed_car_brakes_itself_until_it_is_unplugged() {
    let mut a = Axle::new().unwrap();
    a.run(0.5);
    a.set_gates(Gates::Off);
    a.tow(true);
    a.run(40.0);
    let r = a.reading();
    println!("towed: {r:?}");
    assert!((r.kmh / TOWED - 1.0).abs() < 0.02 && r.region == Region::Rectifying && r.amps < -50.0, "{r:?}");
    let pull = r.tow.unwrap() * super::WHEEL / super::REDUCTION;
    let load = super::road(r.rpm * core::f64::consts::PI / 30.0) - r.torque;
    assert!((pull / load - 1.0).abs() < 0.01 && r.torque < -0.5 * load, "{pull} N·m against {load}");
    a.disconnect();
    a.run(2.0);
    let r = a.reading();
    assert!(r.torque.abs() < 4.0 && r.link > 400.0 && !r.connected, "{r:?}");
    a.tow(false);
    a.set_gates(Gates::Shorted);
    a.step();
    let fast = a.reading().torque;
    let mut hardest = 0.0_f64;
    while a.reading().rpm > 1.0 && a.reading().time < 400.0 {
        a.step();
        hardest = hardest.min(a.reading().torque);
    }
    println!(
        "shorted: {fast:.1} N·m at {TOWED} km/h, {hardest:.1} at its hardest; stopped at {:.0} s",
        a.reading().time
    );
    assert!(
        a.reading().region == Region::Shorted && hardest < 10.0 * fast && a.reading().rpm < 1.0,
        "{:?}",
        a.reading()
    );
}

/// Its coolant at 155 °C, full accelerator past base speed takes strength from its magnets for good: cool again, it gives less
/// torque than one never overheated.
#[test]
fn overheated_magnets_stay_weak() {
    let pull = |soaked: Option<f64>| {
        let mut a = Axle::new().unwrap();
        a.run(0.5);
        if let Some(t) = soaked {
            a.soak(t);
        }
        a.set_demand(1.0);
        a.run(8.0);
        a.set_demand(0.0);
        a.soak(20.0);
        while a.reading().kmh > 30.0 {
            a.set_demand(-0.3);
            a.run(0.1);
        }
        a.set_demand(1.0);
        a.run(0.1);
        (a.reading().torque, a.reading().strength)
    };
    let ((well, whole), (weak, left)) = (pull(None), pull(Some(155.0)));
    println!("from cold {well:.0} N·m, {whole:.3} of its magnets; overheated {weak:.0} N·m, {left:.3}");
    assert!(whole >= 1.0 && left < 0.9 && weak < 0.95 * well);
}

/// Unplugged at rest, its link drains; plugged in again through the pre-charge resistor, its contactors make some hundred
/// amperes at most. With the resistor burnt and a BMS that does not look, the positive one makes over a kiloampere and
/// welds. Wet, the pack opens itself.
#[test]
fn a_pack_plugged_in_without_its_pre_charge_welds_a_contactor() {
    let mut a = Axle::new().unwrap();
    a.run(1.0);
    let after = |a: &mut Axle| {
        a.disconnect();
        a.run(3.0);
        assert!(a.reading().link < 1.0, "{} V", a.reading().link);
        a.connect();
        a.run(1.0);
        let b = a.pack().bms().unwrap();
        (a.reading().connected, b.fault(), b.welded(), b.inrush().value())
    };
    let (on, fault, welded, inrush) = after(&mut a);
    println!("pre-charged: inrush {inrush:.0} A");
    assert!(on && fault.is_none() && welded == [false; 2] && inrush < 400.0, "{inrush} A, {fault:?}");
    a.spoil_precharge();
    let (on, fault, welded, inrush) = after(&mut a);
    println!("without: inrush {inrush:.0} A");
    assert!(
        on && fault.is_none() && welded == [true, false] && inrush > 1_000.0,
        "{on} {fault:?} {welded:?} {inrush} A"
    );
    a.mend();
    a.wet();
    a.run(0.1);
    assert_eq!(a.pack().bms().unwrap().fault(), Some(Fault::Insulation));
    assert!(!a.reading().connected && (a.leak().1.value() - 0.018).abs() < 0.002, "{:?}", a.leak());
    a.mend();
    a.unplug();
    a.connect();
    a.run(0.1);
    let state = |a: &Axle| (a.reading().connected, a.pack().bms().unwrap().fault());
    assert_eq!(state(&a), (false, Some(Fault::Interlock)), "it will not close with a plug out");
    a.unplug();
    a.connect();
    a.run(1.0);
    assert_eq!(state(&a), (true, None));
    a.unplug();
    a.run(0.02);
    assert_eq!(state(&a), (false, Some(Fault::Interlock)), "and opens as one is pulled");
}

/// Its cable crushed as it runs, the pack is shorted: its BMS opens at once on more than its contactors can break, they weld, and the
/// fuse is what ends it, on its first step. Told to connect again it stays dead, and its magnets, turning yet, brake it through the diodes into
/// the short; mended, it drives.
#[test]
fn a_crushed_cable_welds_the_contactors_and_blows_the_fuse() {
    let mut a = Axle::new().unwrap();
    a.set_demand(0.3);
    a.run(3.0);
    assert!(a.reading().connected && !a.pack().fuse().unwrap().is_blown());
    a.crush();
    let from = a.reading().time;
    let mut most = 0.0_f64;
    while a.reading().connected && a.reading().time < from + 5.0 {
        a.step();
        most = most.max(a.reading().amps);
    }
    let (took, b) = (a.reading().time - from, a.pack().bms().unwrap());
    println!("{most:.0} A for {:.0} ms, {:?}, link {:.1} V", took * 1e3, b.fault(), a.reading().link);
    // On its current or on the voltage it takes from the cells, whichever its BMS reads first.
    assert!(b.fault().is_some() && b.welded() == [true; 2]);
    assert!(most > 2_000.0 && took < 0.05 && a.pack().fuse().unwrap().is_blown(), "{most} A, {took} s");
    a.connect();
    a.run(1.0);
    assert!(!a.reading().connected && a.reading().torque < -5.0, "{:?}", a.reading());
    a.mend();
    a.connect();
    a.run(1.0);
    assert!(a.reading().connected && a.reading().torque > 50.0, "{:?}", a.reading());
}

/// The same with a truck's fuse in it: the contactors weld, the fuse melts, and thousands of amps go on through its arc until the cells pass the hundred
/// and some degrees they burn by themselves from. The right fuse leaves them as warm as they were.
#[test]
fn a_trucks_fuse_lets_the_pack_cook() {
    let hottest = |a: &Axle| a.pack().temperatures().iter().fold(0.0_f64, |m, t| m.max(*t)) - 273.15;
    let run = |wrong: bool| {
        let mut a = Axle::new().unwrap();
        a.run(1.0);
        if wrong {
            a.misfuse();
        }
        a.crush();
        a.run(1.0);
        let (amps, early) = (a.reading().amps, hottest(&a));
        a.run(60.0);
        println!(
            "{amps:.0} A a second on, {early:.0} °C, a minute later {:.0} °C, {:?}",
            hottest(&a),
            a.pack().fuse().unwrap().arcing()
        );
        (amps, hottest(&a))
    };
    let (amps, warm) = run(false);
    assert!(amps.abs() < 1.0 && warm < 40.0);
    let (amps, hot) = run(true);
    assert!(amps > 1_500.0 && hot > 130.0, "{amps} {hot}");
}

/// EM-05's machine against one of its size on a dynamometer, a 2012 Nissan Leaf's (80 kW, 280 N·m, 375 V; Burress, Oak Ridge National
/// Laboratory, *Benchmarking State-of-the-Art Technologies*, 2013): its best efficiency over 97 % and between 5,000 and 9,000 rpm,
/// its inverter's over 99 % and the two together over 96 %. Most of what is lost at a cruise is its iron's.
#[test]
fn it_is_as_efficient_as_a_measured_motor() {
    let run = |rpm: f64, torque: f64| {
        let mut drive = TractionDrive::new(Foc::new(em05()), traction_inverter()).with_iron(EM05_IRON);
        let feed = Feed::Battery(Volts::new(375.0), Ohms::new(1e-3));
        let mut link = DcLink::new(Farads::new(1e-3), feed, Volts::new(500.0), Volts::new(375.0));
        let speed = RadiansPerSecond::new(rpm * PI / 30.0);
        for _ in 0..8 {
            drive.step(NewtonMeters::new(torque), speed, &mut link, Seconds::new(DT));
        }
        let shaft = drive.torque().value() * speed.value();
        let own = drive.copper().value() + drive.core().value();
        (shaft / (shaft + own), shaft / drive.dc_power().value(), drive.core().value() / own, shaft)
    };
    let mut best = (0.0, 0.0);
    for rpm in [1_000.0, 3_000.0, 5_000.0, 7_000.0, 9_000.0, 10_000.0] {
        for torque in [10.0, 30.0, 60.0, 109.0, 150.0, 200.0] {
            let (machine, both, iron, shaft) = run(rpm, torque);
            if shaft > 0.97 * torque * rpm * PI / 30.0 {
                println!("{rpm:5.0} rpm {torque:3.0} N·m: {machine:.4} machine, {both:.4} both, iron {iron:.2} of it");
                best = if machine > best.0 { (machine, rpm) } else { best };
            }
        }
    }
    let (machine, both, _, shaft) = run(7_000.0, 109.0);
    assert!((shaft / 80e3 - 1.0).abs() < 0.01, "{shaft} W");
    assert!((0.968..0.975).contains(&machine) && both > 0.96 && both / machine > 0.99, "{machine} {both}");
    assert!((0.97..0.98).contains(&best.0) && (5_000.0..=9_000.0).contains(&best.1), "best {best:?}");
    let (_, _, iron, _) = run(7_000.0, 20.0);
    assert!(iron > 0.6, "{iron}");
}

/// With its inverter's pump stopped, driven hard up to speed and braked again and again, its devices pass 125 °C and their controller lets the car have less; with the pump turning they never do.
#[test]
fn an_inverter_without_its_pump_holds_the_car_back() {
    let hard = |pumped: bool| {
        let mut a = Axle::new().unwrap();
        if !pumped {
            assert!(a.stop_pump());
        }
        a.run(0.5);
        let (mut hottest, mut least) = (0.0_f64, 1.0_f64);
        for round in 0..9 {
            for share in [1.0, -1.0] {
                a.set_demand(share);
                for _ in 0..9 {
                    a.run(1.0);
                    let r = a.reading();
                    (hottest, least) = (hottest.max(r.devices.0), least.min(r.devices.1));
                }
            }
            let r = a.reading();
            println!(
                "pumped {pumped}, round {round}: {:.0} km/h, devices {:.0?}, charge {:.2?}",
                r.kmh, r.devices, r.charge
            );
        }
        (hottest, least)
    };
    let (cool, all) = hard(true);
    let (hot, held) = hard(false);
    assert!(cool < 110.0 && all >= 1.0 && hot > 125.0 && hot < 151.0 && held < 0.8, "{cool} {all} {hot} {held}");
}
