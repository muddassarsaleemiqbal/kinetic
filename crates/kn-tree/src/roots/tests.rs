use kn_math::det;

use super::*;
use crate::{Crown, Species};

fn spruce(breast: f64, height: f64) -> Stem {
    Stem::new(Species::Spruce, Meters::new(breast), Meters::new(height))
}

fn drained(tree: &Stem) -> Roots {
    Roots::new(tree, Bed::Mineral, Meters::new(0.6), 0.0)
}

/// Two sets of trees pulled over, one told by their stems' weight and one by their `D² H`, agree: 43.7 kN·m for each m³ (Lundström
/// and others 2007) against 149 N·m for each kilogram (Nicoll and others 2006), within 8 %; and the work to turn one out of the
/// ground, until its own weight takes it over, is their `20.4 (D² H)^0.79` kJ within a third.
#[test]
fn roots_hold_what_pulled_trees_did() {
    for (breast, height) in [(0.2, 17.0), (0.3, 23.0), (0.45, 29.0)] {
        let tree = spruce(breast, height);
        let (roots, size) = (drained(&tree), breast * breast * height);
        assert!((roots.most.value() / (43.7e3 * size) - 1.0).abs() < 0.08, "{roots:?}");
        let turn = (11.9 * size.powf(-0.53)).to_radians();
        assert!((roots.turn.value() / turn - 1.0).abs() < 1e-3);
        // Turned a little at a time on a stem that does not bend, against its own weight.
        let mut stand = Anchorage::new(roots, NewtonMetersPerRadian::new(1e12));
        let h = tree.heft();
        let topples = (h.stem.value() + h.crown.value()) * 9.81 * h.centre.value();
        let (mut work, mut most) = (0.0, 0.0_f64);
        for n in 1..=20_000 {
            let lean = f64::from(n) * 1e-4;
            let holds = stand.holds([lean, 0.0])[0];
            most = most.max(holds);
            if lean > turn && holds < topples * lean.sin() {
                break;
            }
            work += holds * 1e-4;
        }
        println!("{breast} m: {:.1} kN·m, {:.1} kJ against {:.1}", most / 1e3, work / 1e3, 20.4 * size.powf(0.79));
        assert!((most / roots.most.value() - 1.0).abs() < 1e-3, "{most}");
        assert!((work / (20.4e3 * size.powf(0.79)) - 1.0).abs() < 0.33, "{work} J");
    }
}

/// Half its greatest hold leaves it crooked by `φ_a x³ / (1 + x²)` with `2 x / (1 + x²)` = ½, `x` = 0.2679: 0.0179 of its turn; and a second
/// push to there, any way round, gives no more.
#[test]
fn a_tree_blown_half_over_stands_crooked() {
    let tree = spruce(0.3, 23.0);
    let stem = tree.stiffness(Crown::of(&tree).middle);
    let mut stand = Anchorage::new(drained(&tree), stem);
    let x = 2.0 - 3.0_f64.sqrt();
    let half = 0.5 * stand.roots.most.value();
    let lean = stand.roots.turn.value() * x + half / stem.value();
    let holds = (1..=1000).map(|n| stand.holds([0.0, lean * f64::from(n) / 1000.0])).last().unwrap();
    assert!((holds[1] / half - 1.0).abs() < 1e-6 && holds[0] == 0.0, "{holds:?} {half}");
    let left = stand.set[1];
    assert!((left / (stand.roots.turn.value() * x * x * x / (1.0 + x * x)) - 1.0).abs() < 1e-6, "{left}");
    let _ = stand.holds([0.0, 0.0]);
    let _ = stand.holds([0.0, lean]);
    assert!((stand.set[1] - left).abs() < 1e-9 && (stand.roots.turned() - x).abs() < 1e-6);
}

/// Soaked ground holds a quarter less, peat more, and deep roots a little more.
#[test]
fn wet_ground_lets_go_sooner() {
    let tree = spruce(0.25, 20.0);
    let held = |bed, deep, wet| Roots::new(&tree, bed, Meters::new(deep), wet).most.value();
    let dry = held(Bed::Mineral, 0.6, 0.0);
    assert!((held(Bed::Mineral, 0.6, 1.0) / dry - 0.753).abs() < 1e-3);
    assert!(held(Bed::Peat, 0.6, 1.0) > dry && held(Bed::Mineral, 1.0, 0.0) > dry);
}

/// The gale that takes a spruce standing alone, 0.3 m wide and 23 m tall: the push on its crown's middle, folded to two fifths, with its
/// own weight leaning, passes its roots' hold at some 40 m/s, a hurricane's gust, and 5 m/s sooner in soaked ground.
#[test]
fn a_hurricane_blows_a_lone_spruce_over() {
    use kn_units::{KilogramsPerCubicMeter, MetersPerSecond};
    let tree = spruce(0.3, 23.0);
    let crown = Crown::of(&tree);
    let h = tree.heft();
    let topples = (h.stem.value() + h.crown.value()) * 9.81 * h.centre.value();
    let falls = |soaked: f64| {
        (20..80).map(f64::from).find(|&v| {
            let roots = Roots::new(&tree, Bed::Mineral, Meters::new(0.6), soaked);
            let mut stand = Anchorage::new(roots, tree.stiffness(crown.middle));
            let push = crown.push(KilogramsPerCubicMeter::new(1.2226), MetersPerSecond::new(v)).value();
            // Leant until what holds it meets the push and its weight.
            let mut lean = 0.0;
            for _ in 0..4_000 {
                lean += 2.5e-4;
                if stand.holds([lean, 0.0])[0] > push * crown.middle.value() + topples * det::sin(lean) {
                    return false;
                }
            }
            true
        })
    };
    let (dry, wet) = (falls(0.0).unwrap(), falls(1.0).unwrap());
    println!("{dry} m/s, soaked {wet}");
    assert!((36.0..46.0).contains(&dry) && dry - wet >= 3.0, "{dry} {wet}");
}
