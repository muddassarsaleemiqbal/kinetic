//! The wheel and rail profiles every wheelset runs on, and their contact table: the S1002 wheel on the 60E1 rail
//! (`kn_rail::profile`), the rails inclined 1:40 at 1,435 mm and the wheels' taping lines 0.75 m either side of the
//! track's centre (`rail.md` §2.1).
//!
//! The hunting bench has a wheel of its own, a cone of any slope ([`table_of`]): a 15 mm root and a 70° flange 20 mm
//! long, its tip rounded at S1002's 12 mm, on a crowned rail head (a 300 mm crown and 13 mm corners down to 1:20 faces),
//! as `kn-rail`'s table tests lay them.

use std::f64::consts::PI;

use kn_align::{Piece, Plan, Pose};
use kn_rail::profile::{rail_60e1, rail_at, s1002};
use kn_rail::section::Section;
use kn_rail::table::{ContactTable, Pair};
use kn_units::{Meters, Radians, RadiansPerMeter};
use libm::{asin, atan, sqrt};

/// The wheels' rolling radius on their taping lines.
pub const RADIUS: f64 = 0.46;
/// How far either taping line is from the track's centre.
const TAPING: f64 = 0.75;
/// A frog's flangeways and its check rails', m (EN 13232-3 gives 41 mm for standard gauge).
pub const FLANGEWAY: f64 = 0.041;
/// The track's gauge.
const GAUGE: f64 = 1.435;
/// The profiles' sampling.
const SAMPLE: f64 = 5e-5;

fn m(v: f64) -> Meters {
    Meters::new(v)
}

fn section(start: (f64, f64, f64), pieces: &[Piece]) -> Option<Section> {
    let pose = Pose { x: m(start.0), z: m(start.1), heading: Radians::new(start.2) };
    Section::new(&Plan::new(pose, pieces)?, m(SAMPLE))
}

/// The flanged wheel, its tread a cone of `cone`.
fn flanged(cone: f64) -> Option<Section> {
    let tread = atan(cone);
    let flange = 70f64.to_radians();
    section(
        (0.06, RADIUS - 0.06 * cone, PI - tread),
        &[
            Piece::Line { length: m(0.0898 * sqrt(1.0 + cone * cone)) },
            Piece::Arc { length: m(0.015 * (flange - tread)), curvature: RadiansPerMeter::new(-1.0 / 0.015) },
            Piece::Line { length: m(0.02) },
            // The tip, round to the flange's level lowest and a little up its back (EN 13715's 12 mm).
            Piece::Arc { length: m(0.012 * (flange + 0.5)), curvature: RadiansPerMeter::new(1.0 / 0.012) },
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

/// The new S1002 and the 60E1 as they lie in the track. `None` if a profile cannot be drawn.
#[must_use]
pub fn pair() -> Option<Pair> {
    let (rail, incline) = (rail_60e1()?, Radians::new(atan(1.0 / 40.0)));
    let rail_at = rail_at(&rail, m(GAUGE), incline)?;
    Some(Pair { wheel: s1002(m(RADIUS))?, rail, taping: m(TAPING), rail_at, incline })
}

/// The pair's contact table. `None` if a profile or the table cannot be built.
#[must_use]
pub fn table() -> Option<ContactTable> {
    ContactTable::new(&pair()?)
}

/// The contact table of wheels whose treads are cones of `cone`, on the same rails: more than the new 1:40, a worn
/// tread's hollow stood for by its conicity. `None` if a profile or the table cannot be built.
#[must_use]
pub fn table_of(cone: f64) -> Option<ContactTable> {
    let pair = Pair {
        wheel: flanged(cone)?,
        rail: crowned()?,
        taping: m(TAPING),
        rail_at: m(TAPING),
        incline: Radians::new(atan(1.0 / 40.0)),
    };
    ContactTable::new(&pair)
}
