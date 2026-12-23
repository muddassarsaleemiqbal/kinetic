//! The shutter against its own weights and springs.

use super::*;

fn opened(worked: Worked) -> Shutter {
    let mut s = Shutter::new().unwrap();
    s.lever = 1.0;
    s.run(25.0);
    assert!(s.reading().edge.0 > 3.7, "{:?}", s.reading());
    (s.worked, s.lever) = (worked, 0.0);
    s
}

/// 202 kg hang of it shut and 20 open, its springs carry them within its guides' rub all the way, and so a hand lifts it; with one of them broken a hand does not.
#[test]
fn a_hand_lifts_it_while_both_its_springs_are_whole() {
    let mut worst = 0.0_f64;
    let mut s = Shutter::new().unwrap();
    for k in 0..=19 {
        s.open = 0.2 * f64::from(k);
        s.read(0.0, 0.0);
        let r = s.reading();
        println!("{:.1} m up: {:.0} N hang, {:.0} N lift", s.open, r.hangs, r.lifts);
        worst = worst.max((r.hangs - r.lifts).abs());
    }
    assert!(worst < RUBS.0, "{worst} N");
    let by_hand = |springs: u8| {
        let mut s = Shutter::new().unwrap();
        (s.springs, s.worked, s.lever) = (springs, Worked::Hand, 1.0);
        s.run(15.0);
        s.reading().edge.0
    };
    let (whole, broken) = (by_hand(2), by_hand(1));
    println!("{whole:.2} m with two, {broken:.2} m with one");
    assert!(whole > 3.7 && broken < 0.05);
}

/// Let go half open it stays. With a spring gone it comes down and strikes at some 4 m/s; its catch stops it within 0.4 m.
#[test]
fn a_broken_spring_drops_it_and_the_catch_holds_it() {
    let drops = |catch: bool| {
        let mut s = opened(Worked::Hand);
        s.lever = -1.0;
        while s.reading().edge.0 > 3.0 {
            s.step();
        }
        s.lever = 0.0;
        s.run(3.0);
        let stays = s.reading().edge;
        assert!(stays.1.abs() < 1e-9 && stays.0 > 2.0, "{stays:?}");
        s.catch = catch;
        s.snap();
        s.run(3.0);
        println!("catch {catch}: from {:.2} m, {:?}", stays.0, s.reading());
        (stays.0, s.reading())
    };
    let (_, r) = drops(false);
    assert!(r.edge.0 <= 0.0 && (2.5..6.0).contains(&r.struck) && !r.caught);
    let (from, r) = drops(true);
    assert!(r.caught && from - r.edge.0 < 0.4 && r.edge.1.abs() < 1e-9);
}

/// Its edge's switch turns it round with under 400 N on a person beneath it (EN 12453); without the switch it presses with all its motor has and part of its own weight.
#[test]
fn its_edge_turns_it_round() {
    let onto = |edge: bool| {
        let mut s = opened(Worked::Motor);
        (s.under, s.edge, s.lever) = (true, edge, -1.0);
        s.run(40.0);
        println!("edge {edge}: {:?}", s.reading());
        s.reading()
    };
    let (soft, hard) = (onto(true), onto(false));
    assert!(soft.presses.1 > 30.0 && soft.presses.1 < 400.0 && soft.edge.0 > 3.0);
    assert!(hard.presses.1 > 700.0 && hard.edge.1.abs() < 1e-6);
}

/// Its springs last some 9,500 openings, two years of a dozen a day. The wind rubs it fast in its guides at 20 m/s, and takes its laths out of them at 38.
#[test]
fn years_and_storms_have_it() {
    let mut s = Shutter::new().unwrap();
    let years = 0.5 * f64::from((1..40u32).find(|_| s.half_year()).unwrap());
    println!("{years} years");
    assert!((1.5..4.0).contains(&years) && s.springs == 1);
    let mut s = Shutter::new().unwrap();
    (s.wind, s.lever) = (22.0, 1.0);
    s.run(5.0);
    assert!(s.reading().edge.0 < 0.05 && !s.reading().blown.0, "{:?}", s.reading());
    let out = (20..60).find(|v| {
        s.wind = f64::from(*v);
        s.step();
        s.reading().blown.0
    });
    println!("out at {out:?} m/s");
    assert!((34..43).contains(&out.unwrap()));
}
