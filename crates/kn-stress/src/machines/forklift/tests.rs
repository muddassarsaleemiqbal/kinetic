//! Lifting what it is rated for and more, and braking with it.

use super::*;

const G: f64 = 9.806_65;

/// Standing with 2.5 t 0.62 m out, each fork's heel bends by half the weight times how far out it lies, `W a / 2 S`; S = b t² / 6 = 2.67 × 10⁻⁵ m³. Its forks go up at the lift's speed and
/// its wheels stay down: it would take what `tips_at` says to lift them.
#[test]
fn it_lifts_what_it_is_rated_for() {
    let mut t = Forklift::new(Freight::default()).unwrap();
    t.run(1.5);
    let r = t.reading();
    let hand = 0.5 * 2_500.0 * G * 0.62 / (0.10 * 0.04 * 0.04 / 6.0) * 1e-6;
    println!("{r:?}, by hand {hand:.0} MPa, tips at {:.0} kg", Forklift::tips_at(0.62));
    // How the two share it is the deck's to say, whose edges lie on them where they will: their mean is the load's.
    let mean = 1e-6 * 0.5 * t.bends.iter().sum::<f64>() / (FORK.z * FORK.y * FORK.y / 6.0);
    assert!((mean / hand - 1.0).abs() < 0.1 && r.forks.0 >= mean && r.up < 0.003, "{mean}");
    t.hold(Drives { lift: 1.0, ..Drives::default() });
    t.run(3.0);
    let r = t.reading();
    println!("{r:?}");
    assert!(r.mast.1 > 1.15 && r.up < 0.003 && r.load.1 && r.load.0.abs() < 0.01);
}

/// An eighth more than what balances it, and its back wheels come up instead of its load; an eighth less and it lifts it.
#[test]
fn too_much_lifts_its_back_wheels() {
    let lift = |share: f64| {
        let mass = share * Forklift::tips_at(0.62) - 25.0;
        let mut t = Forklift::new(Freight { mass, ..Freight::default() }).unwrap();
        t.hold(Drives { lift: 0.5, ..Drives::default() });
        t.run(1.5);
        println!("{mass:.0} kg: {:?}", t.reading());
        t.reading().up
    };
    let (over, under) = (lift(1.125), lift(0.875));
    assert!(over > 0.05 && under < 0.005);
}

/// Braked at some 4.5 m/s² from 4 m/s with a damp pallet on level forks, its load goes on ahead: its friction, `√(0.35 × 0.7 × 0.4)` = 0.31, holds 3.1. With the mast tilted back by 9.7° first it
/// holds 4.8, and the load stays.
#[test]
fn it_tilts_back_before_it_brakes() {
    let brakes = |tilt: f64| {
        let mut t = Forklift::new(Freight { mass: 1_000.0, grips: 0.7, ..Freight::default() }).unwrap();
        t.hold(Drives { lift: 0.5, tilt, ..Drives::default() });
        t.run(3.0);
        t.hold(Drives { go: 1.0, ..Drives::default() });
        t.run(3.5);
        println!("driving {:?}", t.reading());
        t.hold(Drives { brake: true, ..Drives::default() });
        t.run(1.5);
        println!("braked {:?}", t.reading());
        t.reading().load.0
    };
    let (level, back) = (brakes(0.0), brakes(1.0));
    assert!(level > 0.10 && back.abs() < 0.03);
}
