//! The section by hand.

use kn_units::{KilogramsPerCubicMeter, MetersPerSecondSquared, PascalSeconds};

use super::*;

const FOIL: Foil = Foil { chord: Meters::new(0.3), thick: 0.1, idle: Radians::new(0.0) };

fn sea() -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(1025.0),
        viscosity: PascalSeconds::new(1.188_3e-3),
        gravity: MetersPerSecondSquared::new(9.806_65),
    }
}

fn run(speed: f64, angle: f64, depth: f64) -> Run {
    Run {
        speed: MetersPerSecond::new(speed),
        angle: Radians::new(angle),
        depth: Meters::new(depth),
        span: Meters::new(3.0),
        aspect: 10.0,
        aired: false,
    }
}

/// Deep, it is a wing of its aspect: `2π α / (1 + 2 / A)`, 5.236 a radian at 10. At the surface its section lifts half as much, and its own
/// downwash is doubled: `π / (1 + π · 2 / (10 π))`, 2.618.
#[test]
fn it_lifts_as_a_wing_deep_down_and_half_as_much_at_the_surface() {
    let lift = |depth: f64| FOIL.carries(&run(5.0, 0.05, depth), &sea()).lift / 0.05;
    let [deep, top] = [lift(1.0e3), lift(0.0)];
    assert!((deep - 5.236).abs() < 0.01 && (top - 2.618).abs() < 0.01, "{deep} and {top}");
    // One chord down, 17/18 of the section's: 5.934, and a downwash of 1.4545 of the wing's own.
    let one = lift(0.3);
    assert!((one - 5.934 / (1.0 + 5.934 * 1.4545 / (10.0 * PI))).abs() < 0.01, "{one}");
}

/// At 20 m/s half a metre down the water stands `σ = (99,625 + 5,026) / 205,000 = 0.5105` over its vapour, so a section a tenth thick starts to
/// cavitate at `4 (√1.5105 − 1.1)` = 0.516. At 40 m/s it has long since, and far past that it carries what a plate with its back in vapour
/// does, `2π sin α / (4 + π sin α) · (1 + σ)`.
#[test]
fn it_cavitates_past_what_the_water_stands_over_its_vapour() {
    let starts = FOIL.cavitates_past(&run(20.0, 0.0, 0.5), &sea());
    assert!((starts - 0.516).abs() < 2.0e-3, "{starts}");
    let below = FOIL.carries(&run(20.0, 0.08, 0.5), &sea());
    let past = FOIL.carries(&run(20.0, 0.16, 0.5), &sea());
    assert!(!below.cavitates && past.cavitates && past.lift < 0.16 / 0.08 * below.lift, "{below:?} {past:?}");
    let fast = FOIL.carries(&run(40.0, 0.2, 0.5), &sea());
    let plate = 2.0 * PI * det::sin(0.2) / (4.0 + PI * det::sin(0.2)) * (1.0 + 0.5105 / 4.0);
    assert!((fast.lift - plate).abs() < 2.0e-3 && fast.cavitates, "{fast:?} against {plate}");
}

/// With air down its back it carries a quarter or so of what it did, and drags with its whole face.
#[test]
fn air_down_its_back_takes_most_of_its_lift() {
    let wet = FOIL.carries(&run(12.0, 0.1, 0.4), &sea());
    let dry = FOIL.carries(&Run { aired: true, ..run(12.0, 0.1, 0.4) }, &sea());
    assert!(
        (0.2..0.5).contains(&(dry.lift / wet.lift)) && dry.drag / dry.lift > 2.0 * wet.drag / wet.lift,
        "{wet:?} {dry:?}"
    );
}
