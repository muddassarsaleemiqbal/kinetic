//! Suspension and steering in the world (`kn-suspension`; `docs/decisions.md` §772): each a compliant row that carries its
//! law's force where it stands, with the law's own slope and damping, so that a stiff one holds at any step.
//!
//! - [`Sprung`]: what stands between two points on two bodies: coils, leaves, a damper, its stops, a gas strut
//!   (`sprung.rs`).
//! - [`Tired`]: what the years and the road take out of its spring, until it breaks (`tired.rs`).
//! - [`Boxed`]: a freight bogie's frame on an axle box (`boxed.rs`).
//! - [`Slung`]: a coach's bogie on its boxes, and its body on its bogies (`slung.rs`).
//! - [`Aired`]: a body on an air spring of an air network, its levelling valve's lever with it (`aired.rs`).
//! - [`Rolled`]: two bodies held together along a third one's axis: an anti-roll bar's wheels (`rolled.rs`).
//! - [`TieRod`]: a rod with a ball at each end (`rolled.rs`).
//! - [`Steering`]: a rack and its column, and what helps them (`steering.rs`).

mod aired;
mod boxed;
mod rolled;
mod slung;
mod sprung;
mod steering;
#[cfg(test)]
mod tests;
mod tired;

pub use aired::Aired;
pub use boxed::Boxed;
pub use rolled::{Rolled, TieRod};
pub use slung::{Rates, Slung};
pub use sprung::{Parts, Shock, Sprung};
pub use steering::{Felt, Steering, Supply};
pub use tired::Tired;

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide, World};

use crate::coupler_rows::Hitch;

/// Two points in the world: the way from the first to the second, how far apart they are and how fast they part, and the
/// sides of a row that pushes them apart.
struct Line {
    length: f64,
    rate: f64,
    sides: [RowSide; 2],
}

/// Where a hitch is, and how fast it goes.
fn point(world: &World, hitch: Hitch) -> Option<(DVec3, DVec3)> {
    let (pose, (v, w)) = (world.pose(hitch.body)?, world.velocity(hitch.body)?);
    let at = pose.transform_point(hitch.point);
    Some((at, v + w.cross(at - pose.position)))
}

/// The line from `a` to `b`; none where one is gone or they are on one another.
fn line(world: &World, [a, b]: [Hitch; 2]) -> Option<Line> {
    let ((pa, va), (pb, vb)) = (point(world, a)?, point(world, b)?);
    let length = (pb - pa).length();
    if length.is_nan() || length <= 1e-6 {
        return None;
    }
    let e = (pb - pa) / length;
    let sides = [
        RowSide::Body { body: a.body, force: -e, point: pa, moment: DVec3::ZERO },
        RowSide::Body { body: b.body, force: e, point: pb, moment: DVec3::ZERO },
    ];
    Some(Line { length, rate: (vb - va).dot(e), sides })
}

/// The row that gives `force` as it stands, going at `rate`, and less of it by `stiffness` and `damping` as it goes on.
fn about(force: f64, (stiffness, damping): (f64, f64), rate: f64) -> ExternalKind {
    // A steady force's row or a pure damper's still needs a place to stand: a thousandth of its force a radian or metre.
    let stiffness = stiffness.max(1e-3 * force.abs()).max(1e-6);
    ExternalKind::Compliant {
        stiffness,
        damping,
        position: -(force + damping * rate) / stiffness,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    }
}

/// A row that holds nothing.
const IDLE: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };
