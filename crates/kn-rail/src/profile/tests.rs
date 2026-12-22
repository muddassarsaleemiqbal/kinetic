//! The drawn profiles against their drawings, and RL-01's second half: the S1002's conicity on the 60E1 (`rail.md` §8).

use libm::{atan, tan};

use super::*;
use crate::table::{ContactTable, Pair};

/// The section's second coordinate where it first crosses `at`, mm.
fn height(section: &Section, at: f64) -> f64 {
    let pair = section.points().windows(2).find(|w| (w[0][0] - 1e-3 * at) * (w[1][0] - 1e-3 * at) <= 0.0).unwrap();
    let [a, b] = [pair[0], pair[1]];
    1e3 * (a[1] + (b[1] - a[1]) * (1e-3 * at - a[0]) / (b[0] - a[0]))
}

/// The rail's arcs drop 0.174 mm at 10.228 mm, 2.303 at 26.0265 and 14.304 at 36 (by hand: `300 − √(300² − 10.228²)`, and on
/// from the centres (7.500, −80.128) and (23.016, −14.949) of its other two), the same either side. The wheel has its radius
/// at the taping line, and its flange stands 28 mm over it at its top, 55 mm in, and 10 mm over it 37.5 mm in.
#[test]
fn the_profiles_are_as_drawn() {
    let rail = rail_60e1().unwrap();
    for (at, down) in [(0.0, 0.0), (10.228, 0.174), (26.0265, 2.303), (35.99, 13.8)] {
        for side in [-1.0, 1.0] {
            let h = height(&rail, side * at);
            assert!((h + down).abs() < if at > 30.0 { 0.35 } else { 1e-3 }, "{h} at {}", side * at);
        }
    }
    let wheel = s1002(Meters::new(0.46)).unwrap();
    for (at, over) in [(60.0, -2.636), (32.158, -0.7795), (0.0, 0.0), (-37.5, 10.0), (-55.0, 28.0)] {
        let r = height(&wheel, at) - 460.0;
        assert!((r - over).abs() < 0.02, "{r} at {at}");
    }
    let face = (height(&wheel, -39.7) - height(&wheel, -38.5)) / 1.2;
    assert!((face - tan(70f64.to_radians())).abs() < 1e-2, "{face}");
    assert!(s1002(Meters::new(0.0)).is_none());
}

/// RL-01: new S1002 wheels 1,500 mm between their taping lines on new 60E1 rails, 1,435 mm apart. Leaning 1:40 their
/// equivalent conicity at 3 mm is the 0.180 that Table 1 of "Wheelset/rail geometric characteristics…" gives (*MATEC Web of
/// Conferences* 254, 01014, 2019, square to the track), within RL-01's 5 %. Leaning 1:20 the same wheels hardly steer at all,
/// and 2 mm more gauge takes a fifth off.
#[test]
fn rl_01_an_s1002_on_a_60e1() {
    let conicity = |gauge: f64, incline: f64| {
        let (rail, incline) = (rail_60e1().unwrap(), Radians::new(atan(incline)));
        let pair = Pair {
            wheel: s1002(Meters::new(0.46)).unwrap(),
            taping: Meters::new(0.75),
            rail_at: rail_at(&rail, Meters::new(gauge), incline).unwrap(),
            rail,
            incline,
        };
        ContactTable::new(&pair).unwrap().conicity(Meters::new(0.003)).unwrap()
    };
    let [new, steep, wide] = [(1.435, 0.025), (1.435, 0.05), (1.437, 0.025)].map(|(g, i)| conicity(g, i));
    println!("{new:.4} leaning 1:40, {steep:.4} leaning 1:20, {wide:.4} at 1,437 mm");
    assert!((new - 0.180).abs() < 0.05 * 0.180, "{new}");
    assert!(steep < 0.02 && (0.7..0.9).contains(&(wide / new)), "{steep}, {wide}");
}
