//! A bolt rusted fast, against hand values.

use kn_corrosion::{Class, Finish, Metal, Segment, Surface};
use kn_structure::Bolt;
use kn_units::{Meters, NewtonMeters, Newtons, Pascals, Seconds, SquareMeters};

use super::close;
use crate::{RustedBolt, Undoing};

const YEAR: f64 = 31_557_600.0;

/// An M12 × 1.75 of `ultimate` strength at `preload` in a 10 mm nut, left bare.
fn m12(ultimate: f64, preload: f64) -> RustedBolt {
    let bolt = Bolt {
        pitch: Meters::new(1.75e-3),
        pitch_diameter: Meters::new(10.863e-3),
        stress_area: SquareMeters::new(84.3e-6),
        head_radius: Meters::new(7.525e-3),
        thread_friction: 0.14,
        head_friction: 0.14,
        ultimate: Pascals::new(ultimate),
        shear_factor: 0.6,
    };
    let bare = Surface::new(Metal::CarbonSteel, Finish::Bare);
    RustedBolt::new(bolt, Newtons::new(preload), Meters::new(0.010), bare)
}

/// Class 8.8 at 41.9 kN: clean it undoes at `F (0.878 − 0.279 + 1.054) mm` = 69.3 N·m, against the 93 it was tightened
/// with. By ISO 9224 a year of coastal air (C4) takes 65 µm, more than the 47.7 µm that fills its threads: the rust adds
/// `30 MPa · π d₂² L / 2` = 55.6 N·m, 124.9 in all, halved by penetrating oil, and it still turns.
#[test]
fn a_year_by_the_sea_seizes_a_bolt() {
    let mut bolt = m12(800e6, 41.9e3);
    assert!(close(bolt.undoes().value(), 69.26, 1e-3), "{:?}", bolt.undoes());
    let year = Seconds::new(YEAR);
    bolt.advance_calendar(year, &[Segment { duration: year, class: Class::C4 }]);
    assert!((bolt.filled() - 1.0).abs() < 1e-12 && close(bolt.undoes().value(), 124.87, 1e-3), "{:?}", bolt.undoes());
    assert_eq!(bolt.undo(NewtonMeters::new(110.0)), Undoing::Holds);
    bolt.oiled = true;
    assert!(close(bolt.undoes().value(), 97.07, 1e-3), "{:?}", bolt.undoes());
    assert_eq!(bolt.undo(NewtonMeters::new(110.0)), Undoing::Turns);
}

/// Mild steel, class 4.6, in a tapped hole 18 mm deep: its shank goes plastic at `0.577 f_ub π d_s³ / 12` = 67.2 N·m,
/// under the 100 N·m of rust in the hole, so it twists off, and stays so.
#[test]
fn a_mild_bolt_twists_off_in_its_hole() {
    let mut bolt = m12(400e6, 15e3);
    bolt.engaged = Meters::new(0.018);
    let years = Seconds::new(3.0 * YEAR);
    bolt.advance_calendar(years, &[Segment { duration: years, class: Class::C3 }]);
    assert!(close(bolt.twists_off().value(), 67.19 + 15.80, 1e-3), "{:?}", bolt.twists_off());
    assert!(bolt.undoes().value() > 120.0);
    assert_eq!([bolt.undo(NewtonMeters::new(90.0)), bolt.undo(NewtonMeters::new(1.0))], [Undoing::Snaps; 2]);
}
