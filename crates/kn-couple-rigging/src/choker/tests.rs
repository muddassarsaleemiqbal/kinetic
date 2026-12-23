//! The choker against the riggers' own tables, and against what makes a pipe run out of a sling.

use kn_units::{Meters, Newtons, Radians};

use super::{Sling, holds, rating, slides};

/// Degrees as radians.
fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

#[test]
fn a_choked_sling_is_worth_what_the_tables_say() {
    // Wire rope, choked wide: three quarters of its straight rating.
    assert!((rating(Sling::Wire, deg(120.0)) - 0.75).abs() < 1e-9);
    assert!((rating(Sling::Wire, deg(180.0)) - 0.75).abs() < 1e-9);
    // Web keeps a little more, as the tables allow.
    assert!((rating(Sling::Web, deg(130.0)) - 0.80).abs() < 1e-9);
    // Drawn in, the table falls away: 87 % of the choker rating at 90°, 74 % at 60°, 62 % at 30°.
    for (angle, share) in [(90.0, 0.87), (60.0, 0.74), (30.0, 0.62)] {
        let want = 0.75 * share;
        let got = rating(Sling::Wire, deg(angle));
        assert!((got - want).abs() < 1e-9, "at {angle}° it keeps {got:.3}, not {want:.3}");
    }
    // A 10 t wire sling may lift 7.5 t choked wide, and 5.6 t choked at 90°.
    let tonnes = |angle: f64| 10.0 * rating(Sling::Wire, deg(angle));
    assert!((tonnes(120.0) - 7.5).abs() < 0.05 && (tonnes(90.0) - 6.53).abs() < 0.05, "{:.2} t", tonnes(90.0));
}

#[test]
fn the_wrap_holds_by_the_capstan_and_a_pipe_slung_off_its_middle_runs_out_of_it() {
    // Once round a pipe is some 270° of wrap: wire holds 2.1 times, web 4.1.
    let (wire, web) = (holds(Sling::Wire, deg(270.0)), holds(Sling::Web, deg(270.0)));
    assert!((2.0..2.3).contains(&wire), "wire holds {wire:.2} times");
    assert!(web > 1.8 * wire, "web holds only {web:.2} times");
    let pipe = Newtons::new(3.0e4);
    let half = Meters::new(3.0);
    // Choked at its middle it hangs level and holds; a quarter of its half-length off, the wire choke still holds.
    assert!(!slides(Sling::Wire, deg(270.0), pipe, (Meters::new(0.0), half)));
    assert!(!slides(Sling::Wire, deg(270.0), pipe, (Meters::new(0.7), half)));
    // Slung well off its middle it runs out of the sling, and a web choke holds where wire does not.
    assert!(slides(Sling::Wire, deg(270.0), pipe, (Meters::new(1.2), half)));
    assert!(!slides(Sling::Web, deg(270.0), pipe, (Meters::new(1.2), half)));
    // A half turn holds far less than a full one.
    assert!(slides(Sling::Wire, deg(180.0), pipe, (Meters::new(0.9), half)));
}
