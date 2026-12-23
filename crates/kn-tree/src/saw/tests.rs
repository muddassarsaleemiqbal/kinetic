//! The saw's cut against hand calculations.

use kn_units::{Meters, NewtonMeters, Seconds};

use super::{Kerf, Saw, Side};
use crate::Species;

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// Cuts from `side` under `moment` until it is through, breaks, sticks or a minute is over: how long, s, and the deepest grip, N.
fn cut(kerf: &mut Kerf, side: Side, moment: f64, until: f64) -> (f64, f64) {
    let moment = NewtonMeters::new(moment);
    let (mut time, mut grip) = (0.0, 0.0_f64);
    while time < 60.0 && kerf.left().value() > until && !kerf.breaks(moment) {
        let bite = kerf.cuts(&Saw::FORESTER, side, moment, DT);
        grip = grip.max(bite.grip.value());
        if bite.rate.value() < 2e-4 {
            break;
        }
        time += DT.value();
    }
    (time, grip)
}

/// A spruce log 0.3 m thick is 0.0707 m² across: 20 kJ, so 6.7 s at 3 kW, and an oak's 1,050/800 times as long.
#[test]
fn a_cut_takes_the_wood_s_energy() {
    let mut spruce = Kerf::new(Species::Spruce, Meters::new(0.3));
    let (time, _) = cut(&mut spruce, Side::Over, 0.0, 1e-4);
    let mut oak = Kerf::new(Species::Oak, Meters::new(0.3));
    let (longer, _) = cut(&mut oak, Side::Under, 0.0, 1e-4);
    println!("{time:.2} s, oak {longer:.2} s");
    assert!((time - 6.67).abs() < 0.2 && (longer / time - 1.3125).abs() < 0.02);
}

/// Whole, it bears `π d³ / 32` times its strength: 81.1 kN m for 0.3 m of spruce. Cut to 0.1 m of the middle it turns by
/// `15.8 M / E' b h²` or so.
#[test]
fn what_is_left_bears_and_turns_as_by_hand() {
    let whole = Kerf::new(Species::Spruce, Meters::new(0.3));
    let by_hand = core::f64::consts::PI / 32.0 * 0.027 * 30.6e6;
    let holds = whole.holds().value();
    println!("{holds:.0} N m, by hand {by_hand:.0}");
    assert!((holds / by_hand - 1.0).abs() < 0.01 && whole.turns(NewtonMeters::new(1e4)).value().abs() < 1e-12);
    let deep = Kerf { over: Meters::new(0.27), ..whole };
    let turn = deep.turns(NewtonMeters::new(100.0)).value();
    // The segment 0.03 m high of a circle 0.3 m across: `r² (a − sin a cos a)`, a = 36.87°, 0.003 68 m²; share 0.9 gives a shape of 0.773.
    let wide = 0.003_68 / 0.03;
    let hand = 24.0 * 100.0 * 0.81 * 0.773 / (6.3e9 / 2.35 * wide * 9e-4);
    println!("{turn:.5} rad, by hand {hand:.5}");
    assert!((turn / hand - 1.0).abs() < 0.02);
}

/// A spruce log 0.5 m thick and 10 m long over bearers at its ends, 1,540 N to the metre, sags with 19.3 kN m at its middle.
/// Cut from above the bar sticks with a good part of it still whole. Cut a third in from above and then from below, it parts.
#[test]
fn a_sagging_log_grips_a_bar_from_above() {
    let sags = 0.25 * core::f64::consts::PI * 0.25 * 800.0 * 9.81 * 100.0 / 8.0;
    let log = Kerf::new(Species::Spruce, Meters::new(0.5));
    let mut over = log;
    let (time, grip) = cut(&mut over, Side::Over, sags, 0.0);
    let stuck = over.left().value();
    println!("{sags:.0} N m: stuck after {time:.1} s, {grip:.0} N, {stuck:.3} m left");
    assert!(stuck > 0.05 && !over.breaks(NewtonMeters::new(sags)) && grip > 0.95 * Saw::FORESTER.stalls().value());
    let mut both = log;
    let (first, none) = cut(&mut both, Side::Over, sags, 0.5 * 2.0 / 3.0);
    let (second, free) = cut(&mut both, Side::Under, sags, 0.0);
    let left = both.left().value();
    println!("{first:.1} s and {second:.1} s, breaks with {left:.3} m left");
    assert!(none <= 0.0 && free <= 0.0 && both.breaks(NewtonMeters::new(sags)) && left > 0.02);
}
