//! VH-04 (`tyres-tracks-rail.md` §5.1): the pull against slip on concrete and on loam.

use super::{Drawbar, Field};

/// The run to its end, spun out.
fn ran(field: Field, bar: f64) -> Drawbar {
    let mut d = Drawbar::new(field, bar).unwrap();
    for _ in 0..90 * 240 {
        if d.step() {
            break;
        }
    }
    let marks = [0.02, 0.05, 0.10, 0.12, 0.15, 0.18].map(|s| (s, d.pull_at(s)));
    println!("{field:?} at {bar} bar: {marks:.3?}, {:.1} mm deep", d.reading().rolled * 1e3);
    assert!(d.reading().over && d.reading().now.slip > 0.29);
    d
}

/// On concrete, the four Nebraska tests' 0.87 to 0.99 of its weight at 10 to 15 % slip.
#[test]
fn on_concrete_it_pulls_as_the_nebraska_tests_did() {
    let d = ran(Field::Concrete, 1.6);
    for slip in [0.10, 0.125, 0.15] {
        let pull = d.pull_at(slip).unwrap();
        assert!((0.87..=0.99).contains(&pull), "{pull} at {slip}");
    }
}

/// On firm loam, 0.45 to 0.60 of its weight at 12 to 18 % slip; let down from 1.6 bar to 0.8, 10 to 18 % more, standing
/// a quarter less deep or better.
#[test]
fn on_loam_it_pulls_half_its_weight_and_more_on_soft_tyres() {
    let (hard, soft) = (ran(Field::Loam, 1.6), ran(Field::Loam, 0.8));
    for slip in [0.12, 0.15, 0.18] {
        let [h, s] = [&hard, &soft].map(|d| d.pull_at(slip).unwrap());
        assert!((0.45..=0.60).contains(&h) && s > h, "{h}, let down {s}, at {slip}");
    }
    let gain = soft.pull_at(0.15).unwrap() / hard.pull_at(0.15).unwrap();
    assert!((1.10..=1.18).contains(&gain), "{gain}");
    assert!(soft.reading().rolled < 0.75 * hard.reading().rolled);
}
