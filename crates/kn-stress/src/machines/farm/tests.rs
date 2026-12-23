//! The genset farm against MECH-06, AC-09 and EM-04 through the coupling.

use super::*;

/// One set takes a block load from no load to `to` at 5 s; returns the frequency's dip (%), its recovery into ±2 %
/// (s), the voltage's dip (per unit) and the last reading.
fn block(make: Genset, to: f64) -> (f64, f64, f64, FarmReading) {
    let mut farm = Farm::build(make, (&[1500.0], 0.0), 1, 1).unwrap();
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
/// the voltage back within 1 %. So does a ship's, two and a half times as large by similarity.
#[test]
fn mech06_block_loads_through_the_alternator_stay_inside_g2() {
    for (make, to) in [(Genset::Hundred, 0.4), (Genset::Hundred, 0.6), (Genset::TwoFifty, 0.4), (Genset::TwoFifty, 0.6)]
    {
        let (dip, recovery, vdip, last) = block(make, to);
        println!(
            "{make:?} 0 → {:.0} %: frequency {dip:.2} %, into ±2 % in {recovery:.2} s; voltage dip {:.1} %; at 15 s {:.3} Hz, {:.4} pu",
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
    // Over a second: within a turn each firing swings the crank 0.7 % either way.
    let (mut hertz, mut steps) = (0.0, 0.0);
    while steps < 240.0 {
        farm.step();
        hertz += farm.reading().hertz;
        steps += 1.0;
    }
    assert!((hertz / steps - 50.0).abs() < 0.05, "{} Hz", hertz / steps);
}

/// Two sets sharing half a set's load; the second's fuel is cut. The first turns it as a motor, taking its engine's friction and
/// pumping, and in five seconds its relay opens its breaker and the first carries on alone.
#[test]
fn a_set_out_of_fuel_is_turned_and_tripped() {
    let mut farm = Farm::new(&[1500.0, 1500.0], 0.04, 2).unwrap();
    farm.set_load(0.5);
    farm.run(10.0);
    farm.sets_mut()[1].fuel(false);
    let from = farm.reading().time;
    let mut most = 0.0_f64;
    while farm.sets()[1].reading().trip.is_none() && farm.reading().time < from + 30.0 {
        farm.step();
        most = most.min(farm.sets()[1].reading().power);
    }
    let after = farm.reading().time - from;
    farm.run(5.0);
    let (one, two) = (farm.sets()[0].reading(), farm.sets()[1].reading());
    println!("motored at {:.1} kW, tripped after {after:.2} s; {one:?}", most / 1e3);
    assert_eq!(two.trip, Some(Trip::ReversePower));
    assert!((5.0..7.0).contains(&after) && (-25e3..-5e3).contains(&most), "{after} s, {most} W");
    assert!(!two.closed && one.trip.is_none() && one.closed && farm.reading().volts > 0.97, "{one:?}");
}

/// Two sets sharing four fifths of a set's load; the second's exciter fails. Its field dies away, it takes its magnetising current off the
/// bus, which sags, and its relay takes it off; the first then carries the load.
#[test]
fn a_set_without_its_field_is_tripped() {
    let mut farm = Farm::new(&[1500.0, 1500.0], 0.04, 2).unwrap();
    farm.set_load(0.8);
    farm.run(10.0);
    farm.sets_mut()[1].excite(false);
    let from = farm.reading().time;
    let (mut least, mut drew) = (1.0_f64, 0.0_f64);
    while farm.sets()[1].reading().trip.is_none() && farm.reading().time < from + 30.0 {
        farm.step();
        least = least.min(farm.reading().volts);
        drew = drew.min(farm.sets()[1].reading().reactive);
    }
    let r = farm.sets()[1].reading();
    let after = farm.reading().time - from;
    println!("{:?} after {after:.2} s: it drew {:.0} kvar and the bus fell to {least:.3}", r.trip, -drew / 1e3);
    assert!(matches!(r.trip, Some(Trip::LossOfField | Trip::OutOfStep)), "{r:?}");
    assert!(drew < -30e3, "{drew} var");
    farm.run(10.0);
    let one = farm.sets()[0].reading();
    assert!(!farm.sets()[1].reading().closed && one.closed && (one.volts - 1.0).abs() < 0.03, "{one:?}");
}

/// The second set's breaker shut by hand 4 Hz fast of the bus and near a half turn out: the current is many times its rating. The two
/// pull into step, or a breaker opens on it, and the bus is still fed.
#[test]
fn a_set_forced_on_out_of_phase_draws_many_times_its_rating() {
    let mut farm = Farm::new(&[1500.0, 1590.0], 0.04, 1).unwrap();
    farm.set_load(0.5);
    farm.run(5.0);
    while farm.scope(1).unwrap().angle.value().to_degrees().abs() < 150.0 {
        farm.step();
    }
    farm.force(1);
    let mut most = 0.0_f64;
    for _ in 0..1_200 {
        farm.step();
        let r = farm.sets()[1].reading();
        most = most.max(r.power.hypot(r.reactive) / r.volts.max(0.05) / 100e3);
        assert!(r.rpm.is_finite() && r.rpm < 2_000.0, "{r:?}");
    }
    let sets = [0, 1].map(|k| farm.sets()[k].reading());
    println!("forced on: {most:.1} times its rated current; {:?}", sets.map(|r| (r.closed, r.trip, r.power)));
    assert!(most > 3.0 && sets.iter().any(|r| r.closed), "{sets:?}");
    assert!((farm.reading().volts - 1.0).abs() < 0.05, "{:?}", farm.reading());
}

/// A set alone, its regulator's sensing lead broken: it reads no volts, drives the field to its ceiling, and the bus goes
/// past a third over before the relay takes the set off and opens its field, which dies away; mended, it builds up again.
#[test]
fn a_broken_sensing_lead_sends_the_volts_up_and_the_set_off() {
    let mut farm = Farm::single().unwrap();
    farm.set_load(0.3);
    farm.run(5.0);
    farm.sets_mut()[0].sense(false);
    let from = farm.reading().time;
    let mut most = 0.0_f64;
    while farm.sets()[0].reading().trip.is_none() && farm.reading().time < from + 20.0 {
        farm.step();
        most = most.max(farm.reading().volts);
    }
    let after = farm.reading().time - from;
    println!("{:?} after {after:.2} s, the bus at {most:.2}", farm.sets()[0].reading().trip);
    assert_eq!(farm.sets()[0].reading().trip, Some(Trip::OverVoltage));
    assert!(most > 1.3 && after < 3.0, "{most} after {after} s");
    farm.run(5.0);
    let r = farm.sets()[0].reading();
    assert!(!r.closed && r.volts < 0.2, "{r:?}");
    farm.sets_mut()[0].sense(true);
    farm.force(0);
    farm.run(10.0);
    assert!((farm.reading().volts - 1.0).abs() < 0.02, "{:?}", farm.reading());
}

/// On two sets sharing a bus over a line at half a set's load each has half of it, whatever their pickups read; the line to
/// the second cut, both put the frequency right by their own, and the load walks from one to the other until the one is
/// turned as a motor and its relay takes it off.
#[test]
fn a_cut_load_share_line_walks_the_load_onto_one_set() {
    let mut farm = Farm::new(&[1500.0, 1500.0], 0.04, 2).unwrap();
    farm.set_sharing(Sharing::Line);
    farm.set_load(0.5);
    farm.run(60.0);
    let [one, two] = [0, 1].map(|k| farm.sets()[k].reading().power);
    println!("on the line: {:.2} and {:.2} kW at {:.3} Hz", one / 1e3, two / 1e3, farm.reading().hertz);
    assert!((one - two).abs() < 0.02 * (one + two), "{one}, {two} W");
    farm.cut_line(Some(1));
    let from = farm.reading().time;
    while farm.sets().iter().all(|s| s.reading().trip.is_none()) && farm.reading().time < from + 900.0 {
        farm.step();
    }
    let sets = [0, 1].map(|k| farm.sets()[k].reading());
    println!("cut: {:?} after {:.0} s", sets.map(|r| r.trip), farm.reading().time - from);
    assert_eq!(sets[1].trip, Some(Trip::ReversePower));
    assert!(sets[0].closed && (farm.reading().hertz - 50.0).abs() < 0.5);
}

/// A set at full load runs within its insulation's rise for as long as it likes; with its louvres stopped up its winding warms on until it burns through, a short at its own
/// terminals that opens its breaker and leaves the bus dead. What it is over the air by at rest in its heat, by hand: its losses through its cooling and its slots.
#[test]
fn an_alternator_that_cannot_breathe_burns() {
    let run = |stifled: bool| {
        let mut f = Farm::single().unwrap();
        for load in [0.3, 0.6, 0.8, 1.0] {
            f.set_load(load);
            f.run(10.0);
        }
        if stifled {
            assert!(f.sets_mut()[0].stifle());
        }
        let mut burnt = None;
        for minute in 1..=80 {
            f.run(60.0);
            let r = f.sets()[0].reading();
            if minute % 5 == 0 || r.warmth.burnt {
                println!(
                    "stifled {stifled}, {minute} min: {:.1} kW, field {:.2}, {:.1?}, closed {}",
                    r.power / 1e3,
                    r.field,
                    r.warmth,
                    r.closed
                );
            }
            if r.warmth.burnt {
                burnt = Some(minute);
                break;
            }
        }
        f.run(2.0);
        (burnt, f)
    };
    let (none, sound) = run(false);
    let r = sound.sets()[0].reading();
    assert!(none.is_none() && (110.0..150.0).contains(&r.warmth.celsius[0]), "{r:?}");
    let (burnt, dead) = run(true);
    assert!(burnt.is_some_and(|m| (40..80).contains(&m)));
    assert!(dead.reading().volts < 0.2, "{:?}", dead.reading());
}

/// Its bearing dry, it warms by its own rubbing, seizes, and stops the engine with it; greased it stands a few degrees over its shield.
#[test]
fn a_dry_bearing_seizes_and_stops_its_set() {
    let run = |dry: bool| {
        let mut f = Farm::single().unwrap();
        f.set_load(0.5);
        if dry {
            assert!(f.sets_mut()[0].starve_bearing());
        }
        for _ in 0..10 {
            f.run(60.0);
            let r = f.sets()[0].reading();
            println!("dry {dry}: {:.0} s {:.0} rpm, {:.1?}", f.reading().time, r.rpm, r.warmth);
        }
        f.sets()[0].reading()
    };
    let (greased, dry) = (run(false), run(true));
    assert!(greased.rpm > 1_490.0 && greased.warmth.celsius[2] - greased.warmth.celsius[1] < 6.0);
    assert!(dry.warmth.seized && dry.rpm < 1.0, "{dry:?}");
}
