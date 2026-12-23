//! The splitter at work.

use super::{Site, Splitter, Wooden};

/// The splitter running, `wooden` on it and its ram on the way.
fn at(wooden: Wooden) -> Splitter {
    let mut s = Splitter::new().unwrap();
    s.switch();
    s.run(2.0);
    assert!(s.lay(wooden));
    s.push_lever(1.0);
    s
}

/// Its ram runs out on both gears at some 0.1 m/s, a clear log takes some 20 to 30 kN that both gears have, and one with a knot three times
/// that, where the large gear is let go and the ram creeps on through on the small one. The motor never has much more than its load.
#[test]
fn it_splits_what_it_is_made_for() {
    for (wooden, least, most, lets) in
        [(Wooden::Beech, 14.0, 24.0, false), (Wooden::Spruce, 25.0, 40.0, true), (Wooden::Knot, 60.0, 90.0, true)]
    {
        let mut s = at(wooden);
        let (mut let_go, mut slowest, mut amps) = (false, f64::MAX, 0.0_f64);
        while s.reading().time < 14.0 && !s.reading().split {
            s.step();
            let r = s.reading();
            let_go |= r.oil.2;
            amps = amps.max(r.motor.1);
            if r.ram.2 > 5.0 && !r.split {
                slowest = slowest.min(r.ram.1);
            }
        }
        let r = s.reading();
        println!("{wooden:?}: {:.0} kN, slowest {:.3} m/s, up to {amps:.1} A, {r:.2?}", r.most, slowest);
        assert!(r.split && r.settled && (least..most).contains(&r.most) && let_go == lets, "{wooden:?} {r:?}");
        assert!(amps < 16.0, "{amps} A");
    }
}

/// The fork stops it: the relief valve blows at 200 bar and 157 kN, the motor on its rated load. With the unloading valve stuck, both
/// gears at that pressure ask for more than three times that: the motor stalls and its relay takes it off.
#[test]
fn a_fork_stops_it_and_a_stuck_valve_stalls_its_motor() {
    let mut s = at(Wooden::Fork);
    s.run(8.0);
    let r = s.reading();
    println!("stopped: {r:.2?}");
    assert!(!r.split && r.oil.0 > 198.0 && r.ram.1.abs() < 1e-3 && r.motor.0 > 1_440.0 && !r.motor.3, "{r:?}");
    let mut s = at(Wooden::Fork);
    assert!(s.stick());
    s.run(8.0);
    let r = s.reading();
    println!("stalled: {r:.2?}");
    assert!(!r.split && r.motor.0 < 400.0 && r.motor.1 > 40.0);
    s.run(20.0);
    assert!(s.reading().motor.3 && !s.on(), "{:?}", s.reading());
}

/// Its lever takes the ram back, faster than out by the rod's room, and the next log goes on only once the wedge is clear.
#[test]
fn it_goes_back_for_the_next_log() {
    let mut s = at(Wooden::Beech);
    s.run(6.0);
    assert!(s.reading().split && !s.lay(Wooden::Spruce));
    s.push_lever(-1.0);
    s.run(0.8);
    println!("{:.2?}", s.reading().ram);
    assert!(s.reading().ram.1 < -0.11);
    s.run(6.0);
    s.push_lever(0.0);
    assert!(s.lay(Wooden::Spruce) && s.reading().done == 1);
}

/// Dust in the tank: a pinch while it idles goes into the filter and does nothing; one while it pushes opens its small gear's gap by a
/// tenth or so. A handful fills the filter, whose bypass valve lets the rest by, and the gears it grinds let the fork's push go. New oil,
/// filter and pump mend it.
#[test]
fn a_handful_of_dust_wears_out_its_pump() {
    let mut s = at(Wooden::Fork);
    s.push_lever(0.0);
    s.spill();
    let dirty = s.reading().filter.0;
    s.run(240.0);
    let idle = s.reading();
    println!("{dirty:?}, then idle {idle:.2?}");
    assert!(idle.gears.0[1] < 1.02 && idle.filter.0[1] < 18);
    s.push_lever(1.0);
    s.run(6.0);
    let new = s.reading();
    s.spill();
    s.run(120.0);
    let one = s.reading();
    println!("one {one:.2?}");
    assert!((1.05..1.3).contains(&one.gears.0[1]) && one.ram.2 > 0.95 * new.ram.2 && !one.filter.3);
    for _ in 0..18 {
        s.spill();
        s.run(30.0);
    }
    let many = s.reading();
    println!("many {many:.2?}");
    assert!(many.filter.2 > 0.2 && many.filter.3 && many.ram.2 < 0.9 * new.ram.2 && many.settled);
    s.service();
    s.run(5.0);
    assert!(s.reading().ram.2 > 0.97 * new.ram.2, "{:.2?}", s.reading());
}

/// A rag over its strainer: the pump draws bubbles, and the ram creeps; off again, it runs as it did.
#[test]
fn a_rag_over_its_strainer_starves_it() {
    let mut s = at(Wooden::Beech);
    s.run(0.4);
    let free = s.reading().ram.1;
    assert!(s.rag());
    s.push_lever(-1.0);
    s.run(1.5);
    s.push_lever(1.0);
    s.run(0.5);
    let r = s.reading();
    println!("free {free:.3} m/s, starved {r:.2?}");
    assert!(r.ram.1 < 0.6 * free && r.gears.1 < 0.7 && r.settled);
    assert!(!s.rag());
    s.push_lever(-1.0);
    s.run(6.0);
    s.push_lever(1.0);
    s.run(0.4);
    assert!((s.reading().ram.1 - free).abs() < 0.1 * free);
}

/// With a small solenoid valve in place of its lever's it still goes, its oil taking most of what the solenoid has over its spring, but both ways cost ten
/// times the pressure and the motor half as much again; and on the way back it holds three times the pressure of its lever's valve and the ram is slower.
#[test]
fn a_small_solenoid_valve_is_near_its_limit() {
    let does = |button: bool| {
        let mut s = Splitter::new().unwrap();
        s.switch();
        s.run(2.0);
        assert!(!button || s.swap_valve());
        s.push_lever(1.0);
        s.run(1.5);
        let out = s.reading();
        s.push_lever(-1.0);
        s.run(0.8);
        println!("button {button}: out {out:.2?}\nback {:.2?}", s.reading());
        (out, s.reading())
    };
    let ((out, back), (slow, slower)) = (does(false), does(true));
    assert!(slow.spool.1 > 30.0 && slow.spool.1 < 38.0 && out.spool.1 < 15.0);
    assert!(slow.oil.0 > 5.0 * out.oil.0 && slow.motor.1 > 1.3 * out.motor.1);
    assert!(slower.oil.0 > 3.0 * back.oil.0 && slower.ram.1.abs() < 0.8 * back.ram.1.abs());
}

/// Its working hose (§871): new, it holds the relief valve's 200 bar on a hard log. After some seasons in the sun, rubbing on the frame, it splits there, the oil
/// goes to the tank instead of the ram, and the ram stands. A new hose and it splits again.
#[test]
fn a_perished_hose_splits_at_the_relief_valves_pressure() {
    let mut s = Splitter::new().expect("a circuit for its motor");
    s.switch();
    s.run(2.0);
    s.lay(Wooden::Fork);
    s.push_lever(1.0);
    s.run(4.0);
    let hard = s.reading();
    println!("new: {:?} {:.0} bar, hose {:?}", hard.burst, hard.oil.0, hard.hose);
    assert!(hard.oil.0 > 150.0 && !hard.burst && hard.hose.0 > 200.0);
    let mut seasons = 0;
    while !s.reading().burst && seasons < 12 {
        s.season();
        s.run(1.0);
        seasons += 1;
    }
    let gone = s.reading();
    println!("{seasons} seasons: hose {:?}, ram at {:.3} m, {:.0} bar", gone.hose, gone.ram.0, gone.oil.0);
    assert!((3..10).contains(&seasons) && gone.burst && gone.hose.3 > 10.0);
    assert!(gone.ram.1 < 0.1 * hard.ram.1.max(1e-3) && gone.oil.0 < 0.7 * hard.oil.0);
    s.rehose();
    s.run(1.0);
    let mended = s.reading();
    println!("mended: {:?}", mended.hose);
    assert!(!mended.burst && mended.hose.0 > 200.0 && mended.ram.1 > 0.0);
}

/// A night in the frost: its VG 46 is some 60 times as thick as it works at. The strainer lets a third of it by, the pump drawing bubbles, most of what comes
/// back goes round the filter, the idling motor has half again its current and the ram creeps. On VG 22, a quarter as thick, it runs all but as
/// ever, and its own losses have it at some 20 °C in half an hour.
#[test]
fn a_frosty_morning_wants_winter_oil() {
    let mut s = Splitter::new().unwrap();
    s.leave(Site::Frost);
    s.switch();
    s.run(4.0);
    let idles = s.reading();
    s.push_lever(1.0);
    s.run(1.0);
    let creeps = s.reading();
    println!("idles: {idles:.2?}\ncreeps: {creeps:.2?}");
    assert!((1_500.0..2_500.0).contains(&idles.warm.1) && idles.gears.1 < 0.45 && idles.filter.2 > 0.5);
    assert!(idles.motor.1 > 1.4 * 6.1 && creeps.ram.1 < 0.07);
    s.push_lever(-1.0);
    s.run(5.0);
    s.service();
    s.push_lever(1.0);
    s.run(1.0);
    let cold = s.reading();
    println!("on winter oil: {cold:.2?}");
    assert!(cold.ram.1 > 1.3 * creeps.ram.1 && cold.filter.2 > 0.3);
    s.push_lever(0.0);
    s.run(1_800.0);
    let warm = s.reading();
    println!("warm: {warm:.2?}");
    assert!((10.0..25.0).contains(&warm.warm.0) && warm.motor.1 < 7.0 && warm.filter.2 < 0.01 && warm.settled);
}

/// A summer's afternoon in the sun: the tank stands at 50 °C before it has done anything, and a quarter of an hour with the ram held on a fork too hard for
/// it, the small gear's 4.7 kW over the relief valve, takes its oil to 100 °C, where its life is a tenth of what it was made for.
#[test]
fn held_on_the_relief_valve_in_the_sun_it_cooks_its_oil() {
    let mut s = Splitter::new().unwrap();
    s.leave(Site::Summer);
    let parked = s.reading().warm.0;
    s.switch();
    s.run(2.0);
    assert!(s.lay(Wooden::Fork));
    s.push_lever(1.0);
    s.run(900.0);
    let r = s.reading();
    println!("in the sun {parked:.1} °C, then {r:.2?}");
    assert!((45.0..58.0).contains(&parked) && (90.0..110.0).contains(&r.warm.0) && r.warm.1 < 9.0 && r.settled);
}

/// Its pressure line's flange on slack bolts. At 4 kN each its gasket has 16 kN, which by ASME's Appendix 2 with four fifths of the end force
/// off it is tight to 71 % of 200 bar: ¼π·30²·0.8 + π·30·3·2 mm² = 2 262 mm² a bolt load of 16 kN holds 71 bar. So it is dry while the
/// motor idles, and with the ram held on a fork at the relief valve's 200 bar it sprays. Tightened, it is dry again.
#[test]
fn a_slack_flange_leaks_only_when_the_ram_pushes() {
    let mut s = Splitter::new().expect("a circuit for its motor");
    s.switch();
    s.run(2.0);
    let left = (0..2).map(|_| s.shake()).last().unwrap();
    s.run(1.0);
    let idles = s.reading();
    s.lay(Wooden::Fork);
    s.push_lever(1.0);
    s.run(4.0);
    let hard = s.reading();
    println!(
        "{left:.1} kN a bolt: idles at {:.1} bar {:?}, pushes at {:.0} {:?}",
        idles.oil.0, idles.flange, hard.oil.0, hard.flange
    );
    assert!((left - 4.0).abs() < 1e-9 && idles.oil.0 < 60.0 && idles.flange.1.abs() < 1e-9);
    assert!(hard.oil.0 > 71.0 && hard.flange.1 > 0.1 && hard.settled);
    s.tighten();
    s.run(1.0);
    let mended = s.reading();
    println!("tight: {:.0} bar {:?}", mended.oil.0, mended.flange);
    assert!(mended.flange.1.abs() < 1e-9 && mended.oil.0 > 150.0);
}
