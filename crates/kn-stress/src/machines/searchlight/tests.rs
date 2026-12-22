//! The searchlight: what its contacts do to its light and what its jack does at its ends.

use super::Searchlight;

fn lit() -> Searchlight {
    let mut s = Searchlight::new().unwrap();
    s.run(2.0);
    assert!(s.reading().lamp.1 > 0.7, "{:?}", s.reading());
    s
}

/// The least and the most light over `seconds`.
fn light(s: &mut Searchlight, seconds: f64) -> (f64, f64) {
    let (mut least, mut most) = (f64::MAX, 0.0_f64);
    let end = s.reading().time + seconds;
    while s.reading().time < end {
        s.step();
        least = least.min(s.reading().lamp.1);
        most = most.max(s.reading().lamp.1);
    }
    (least, most)
}

/// Turning at 10 r/min on clean rings its light is steady; with nine tenths of them dirty it goes out several times a turn.
#[test]
fn dirty_rings_make_it_flicker() {
    let mut s = lit();
    (0..2).for_each(|_| assert!(s.turn(true) > 0.0));
    let clean = light(&mut s, 12.0);
    (0..3).for_each(|_| assert!(s.foul() > 0.0));
    let dirty = light(&mut s, 12.0);
    println!("clean {clean:.2?}, dirty {dirty:.2?}, {:?}", s.reading());
    assert!(clean.0 > 0.95 * clean.1 && dirty.0 < 0.3 * clean.0 && dirty.1 > 0.8 * clean.1);
    assert!(s.reading().rings.2 > 4 && s.reading().settled);
    assert_eq!(s.foul(), 0.0);
    s.run(2.0);
    assert!(light(&mut s, 6.0).0 > 0.95 * clean.1);
}

/// Latched, its plug rides a bad road for ten minutes. Not quite home it is good for as long as the road is, and on a bad one the light goes out.
#[test]
fn a_plug_not_home_puts_it_out() {
    let mut s = lit();
    s.rough();
    s.run(600.0);
    assert!(s.reading().lamp.1 > 0.7 && s.reading().plug.3 == 0);
    s.rough();
    assert!(!s.plug());
    s.run(60.0);
    assert!(s.reading().lamp.1 > 0.7, "{:?}", s.reading());
    s.rough();
    s.run(60.0);
    println!("{:?}", s.reading());
    assert!(s.reading().lamp.1 < 0.01 && s.reading().plug.3 > 0);
    s.mend();
    s.run(2.0);
    assert!(s.reading().lamp.1 > 0.7);
}

/// It lifts 1.5 kN at some centimetre a second, stands with its key let go, and stops at its limit switch. With that bridged it stalls at its end at
/// over 20 A and blows its fuse. Frozen in, it tears itself out with its weight to help it and stalls against it when that adds to the bond.
#[test]
fn its_jack_holds_stalls_and_freezes() {
    let mut s = lit();
    s.weigh();
    s.tilt(1.0);
    s.run(4.0);
    let up = s.reading();
    s.tilt(0.0);
    s.run(1.0);
    let still = s.reading();
    s.run(60.0);
    println!("{up:?}\n{still:?}");
    assert!((5.0..25.0).contains(&up.rod.1) && up.motor.0 > 2.0 && s.reading().rod == still.rod);
    s.tilt(1.0);
    s.run(30.0);
    assert!((s.reading().rod.0 - 150.0).abs() < 0.1 && s.reading().motor.0.abs() < 0.01 && !s.reading().fuses[1]);
    assert!(!s.bridge());
    let mut most = 0.0_f64;
    for _ in 0..240 * 30 {
        s.step();
        most = most.max(s.reading().motor.0);
    }
    println!("stalls at {most:.0} A: {:?}", s.reading());
    assert!(most > 20.0 && s.reading().fuses == [false, true] && s.reading().lamp.1 > 0.7);
    s.mend();
    s.bridge();
    s.freeze();
    s.tilt(-1.0);
    s.run(2.0);
    assert!(s.reading().ice == 0.0 && s.reading().rod.1 < -5.0, "{:?}", s.reading());
}
