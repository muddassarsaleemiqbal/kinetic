//! The site through a mains failure.

use kn_couple_machines::UpsState;

use super::{Standby, StandbyReading};

/// Runs `seconds`, handing each step's reading to `see`.
fn watch(s: &mut Standby, seconds: f64, mut see: impl FnMut(StandbyReading)) {
    let end = s.reading().time + seconds;
    while s.reading().time < end {
        s.step();
        see(s.reading());
    }
}

/// On the mains the regulator puts its bank in and the board's power factor goes from under 0.76 to over 0.96; one pump empties the pit
/// between its floats, and the other has the next turn.
#[test]
fn it_runs_on_its_mains() {
    let mut s = Standby::new().unwrap();
    s.run(1.0);
    let first = s.reading().factor();
    s.pour(true);
    let mut turns = Vec::new();
    let mut last = [false; 2];
    watch(&mut s, 900.0, |r| {
        for (k, (on, was)) in r.panel.1.into_iter().zip(last).enumerate() {
            if on && !was {
                turns.push(k);
            }
        }
        last = r.panel.1;
        assert!(r.level > 0.4 && r.level < 1.5 && r.panel.0 | (r.time < 1.6), "{r:?}");
    });
    let r = s.reading();
    println!("{first:.3} then {:.3}, {:.1} kvar in; turns {turns:?}\n{r:.2?}", r.factor(), r.bank / 1e3);
    assert!(first < 0.78 && r.factor() > 0.96 && r.settled);
    assert!(turns.len() >= 2 && turns.windows(2).all(|w| w[0] != w[1]));
}

/// The mains go with both pumps at work. The rack never sees it; the board is on the set within 15 s, the bank out; the pumps come back one after
/// the other and the pit does not run over; the set's voltage dips by less than a fifth as they start. With the mains back twenty
/// seconds the board goes back to them, and half a minute later the set stops.
#[test]
fn it_bridges_a_failure() {
    let mut s = Standby::new().unwrap();
    s.pour(true);
    s.pour(true);
    while s.reading().panel.1 != [true; 2] {
        s.step();
    }
    s.run(3.0);
    assert!(!s.cut());
    let (mut dark, mut rack, mut dip) = (0.0, f64::MAX, f64::MAX);
    let mut starts = [f64::MAX; 2];
    let t0 = s.reading().time;
    watch(&mut s, 60.0, |r| {
        dark += if r.board < 0.5 { Standby::dt() } else { 0.0 };
        rack = rack.min(r.ups.output);
        if r.position == 2 && r.time > t0 + 1.0 {
            dip = dip.min(r.board);
            for (start, on) in starts.iter_mut().zip(r.panel.1) {
                *start = if on { start.min(r.time) } else { *start };
            }
        }
    });
    let r = s.reading();
    println!("dark {dark:.1} s, rack {rack:.3}, dip {dip:.3}, starts {:.1?}\n{r:.3?}", starts.map(|t| t - t0));
    assert!(dark < 15.0 && rack > 0.97 && dip > 0.8);
    assert!(r.position == 2 && r.bank == 0.0 && r.panel.0 && r.over == 0.0 && r.ups.state == UpsState::Mains);
    assert!((starts[1] - starts[0] - 3.0).abs() < 0.1, "one three seconds after the other");
    assert!((r.set.hertz - 50.0).abs() < 0.5 && r.set.power > 30e3);
    assert!(s.cut());
    let mut returned = f64::MAX;
    let t1 = s.reading().time;
    watch(&mut s, 60.0, |r| {
        if r.position == 0 {
            returned = returned.min(r.time - t1);
        }
    });
    s.run(20.0);
    let r = s.reading();
    println!("back after {returned:.1} s\n{r:.3?}");
    assert!((20.0..22.0).contains(&returned) && r.set.rpm < 1_000.0 && !r.set.closed && r.factor() > 0.96);
}

/// With its panel fed from the board, the controller stops with the mains and starts anew with the set. And a set with no fuel never takes the
/// board: the rack lives on its battery alone.
#[test]
fn what_it_loses_without_its_parts() {
    let mut s = Standby::new().unwrap();
    s.run(5.0);
    assert!(!s.swap_supply());
    s.run(1.0);
    s.cut();
    let mut stopped = false;
    watch(&mut s, 30.0, |r| stopped |= !r.panel.0);
    let r = s.reading();
    assert!(stopped && r.panel.0 && r.position == 2, "{r:?}");
    let mut s = Standby::new().unwrap();
    assert!(!s.starve());
    s.run(5.0);
    s.cut();
    s.run(30.0);
    let r = s.reading();
    println!("{r:.3?}");
    assert!(r.position == 0 && r.board < 0.01 && r.ups.state == UpsState::Battery && r.ups.output > 0.97);
}

/// Capacitor contactors take each step in with some 200 A. Plain ones take the second step in with thousands, beside the first, and weld: when the set takes the board the bank is still in.
#[test]
fn plain_contactors_weld_on_a_bank() {
    let held = |wired: bool| {
        let mut s = Standby::new().unwrap();
        if !wired {
            assert!(!s.swap_contactors());
        }
        s.run(20.0);
        let on = s.reading();
        s.cut();
        s.run(20.0);
        println!("wired {wired}: {:?}, {:.1} kvar; then {:.1}", on.contactors, 1e-3 * on.bank, 1e-3 * s.reading().bank);
        (on, s.reading())
    };
    let (on, set) = held(true);
    assert!(on.contactors.0 == 0 && on.contactors.1 < 250.0 && set.bank == 0.0 && set.position == 2);
    let (on, set) = held(false);
    assert!(on.contactors.0 >= 1 && on.contactors.1 > 2_000.0 && set.bank > 5e3);
}

/// At night, its works standing and its bank left in by hand, the site goes on its set: 50 kvar by 2.2 of reactance on 100 kVA is past what no field holds, the voltage climbs, and the set trips on it. With the bank on its regulator
/// it runs on.
#[test]
fn a_bank_left_in_drives_a_set_over_its_voltage() {
    let night = |by_hand: bool| {
        let mut s = Standby::new().unwrap();
        s.stop_works();
        if by_hand {
            s.hand();
        }
        s.run(5.0);
        s.cut();
        let mut most = 0.0_f64;
        watch(&mut s, 40.0, |r| most = most.max(if r.position == 2 { r.board } else { 0.0 }));
        println!("by hand {by_hand}: {most:.2} of its voltage, {:.3?}", s.reading());
        (most, s.reading())
    };
    let (most, r) = night(false);
    assert!(most < 1.05 && r.set.closed && r.set.trip.is_none());
    let (most, r) = night(true);
    assert!(most > 1.09 && r.set.trip.is_some() && !r.set.closed);
}
