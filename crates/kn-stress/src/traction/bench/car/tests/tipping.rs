//! A tipper across a slope.

use super::super::tipping::{Parked, Tipped, Tipper};

/// Runs it to its end: that, and how it stood with its bed at its highest.
fn ran(slope: f64, runs: bool) -> (Tipped, Tipped) {
    let mut t = Tipper::new(Parked { slope: slope.to_radians(), runs }).unwrap();
    let mut high = Tipped::default();
    while !t.step() {
        let r = t.reading();
        if r.bed >= high.bed - 1e-6 && !r.over {
            high = r;
        }
        assert!(r.time < 90.0, "{r:?}");
    }
    println!("{slope}°, runs {runs}: {high:.3?} to {:.3?}", t.reading());
    assert_eq!(t.world().faults(), 0);
    (t.reading(), high)
}

/// By hand on 10° with the bed at 45°: 10 t of clay 2.5 m up the bed from its hinge and 0.25 over its floor are 3.1 m high, the bed's 2.35 t about as high,
/// and the lorry's 6.3 t at 0.95: 2.3 m for all of it with its springs down. Its middle has gone 2.3 tan 10° = 0.41 m down the slope, and its 2.3° of lean
/// about its axles 0.07 m more, of the 1.05 m to its low wheels: the high ones keep 27 % of the weight. Its low springs give more the more they carry,
/// so it goes over well before the 25° at which a stiff one would. Sand is out at 20° of bed.
#[test]
fn a_load_that_hangs_on_takes_a_tipper_over() {
    let (end, high) = ran(10.0, false);
    let share = high.loads[1] / (high.loads[0] + high.loads[1]);
    let lever = (0.5 - share) * 2.1;
    assert!(!end.over && (lever / 0.48 - 1.0).abs() < 0.12, "{share} {lever} {high:?}");
    assert!((1.8..2.8).contains(&high.lean.to_degrees()) && end.left > 9_990.0);
    let (clay, _) = ran(20.0, false);
    let (sand, _) = ran(20.0, true);
    assert!(clay.over && !sand.over && sand.left < 1.0);
}
