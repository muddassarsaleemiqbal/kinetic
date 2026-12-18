//! The wheel and rail profiles every wheelset runs on, and their contact table: `kn_rail`'s flanged wheel (a 1:40
//! tread from 60 mm out of its taping line, a 15 mm root and a 70° flange 20 mm long) on its crowned rail head (a
//! 300 mm crown and 13 mm corners down to 1:20 faces), the rails inclined 1:40 and their taping lines 0.75 m either
//! side of the track's centre, as `kn-rail`'s table tests and `kn-couple-traction`'s RL-04 and RL-06 cases lay them
//! (`rail.md` §2.1). The flange's 70° and Nadal's limit on it are those cases' too.

use std::f64::consts::PI;

use kn_align::{Piece, Plan, Pose};
use kn_rail::section::Section;
use kn_rail::table::{ContactTable, Pair};
use kn_units::{Meters, Radians, RadiansPerMeter};
use libm::{asin, atan, sqrt};

/// The wheels' rolling radius on their taping lines.
pub const RADIUS: f64 = 0.46;
/// How far either taping line is from the track's centre.
const TAPING: f64 = 0.75;
/// The profiles' sampling.
const SAMPLE: f64 = 5e-5;

fn m(v: f64) -> Meters {
    Meters::new(v)
}

fn section(start: (f64, f64, f64), pieces: &[Piece]) -> Option<Section> {
    let pose = Pose { x: m(start.0), z: m(start.1), heading: Radians::new(start.2) };
    Section::new(&Plan::new(pose, pieces)?, m(SAMPLE))
}

/// The flanged wheel.
fn flanged() -> Option<Section> {
    let tread = atan(1.0 / 40.0);
    let flange = 70f64.to_radians();
    section(
        (0.06, RADIUS - 0.06 / 40.0, PI - tread),
        &[
            Piece::Line { length: m(0.0898 * sqrt(1.0 + 1.0 / 1600.0)) },
            Piece::Arc { length: m(0.015 * (flange - tread)), curvature: RadiansPerMeter::new(-1.0 / 0.015) },
            Piece::Line { length: m(0.02) },
        ],
    )
}

/// The crowned rail head, its crown's top at its origin.
fn crowned() -> Option<Section> {
    let (face, top) = (atan(20.0), asin(0.025 / 0.3));
    let pieces = [
        Piece::Line { length: m(0.012) },
        Piece::Arc { length: m(0.013 * (face - top)), curvature: RadiansPerMeter::new(-1.0 / 0.013) },
        Piece::Arc { length: m(0.3 * 2.0 * top), curvature: RadiansPerMeter::new(-1.0 / 0.3) },
        Piece::Arc { length: m(0.013 * (face - top)), curvature: RadiansPerMeter::new(-1.0 / 0.013) },
        Piece::Line { length: m(0.012) },
    ];
    let at = Plan::new(Pose { x: m(0.0), z: m(0.0), heading: Radians::new(face) }, &pieces)?
        .sample(m(0.012 + 0.013 * (face - top) + 0.3 * top))
        .pose;
    section((-at.x.value(), -at.z.value(), face), &pieces)
}

/// The pair's contact table. `None` if a profile or the table cannot be built.
#[must_use]
pub fn table() -> Option<ContactTable> {
    let pair = Pair {
        wheel: flanged()?,
        rail: crowned()?,
        taping: m(TAPING),
        rail_at: m(TAPING),
        incline: Radians::new(atan(1.0 / 40.0)),
    };
    ContactTable::new(&pair)
}
