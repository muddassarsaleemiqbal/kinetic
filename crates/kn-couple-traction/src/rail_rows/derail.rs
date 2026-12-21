//! A derailed wheelset (`rail.md` §4.1's `WheelsetState::Derailed`): once a wheel has climbed its flange past the top
//! of its rail, the rails hold it no more, and its wheels run on the sleepers the rail stood on.
//!
//! - **When:** a wheel seated further out than the contact table's crest ([`kn_rail::table::ContactTable::crest`]), the
//!   offset at which its flange's tip stands on the rail's crown (or its 30 mm end, the tip then level on the crown), has nothing left to climb: the next bit of travel
//!   drops it over the far side, and the other wheel into the four-foot. The wheelset is derailed from then on; putting
//!   it back on its rails is a recovery crane's work, a new [`Wheelset`].
//! - **On the sleepers:** each wheel stands on its flange's tip on a flat bed one rail's height, [`RAIL`], under the
//!   rails' datum: a one-sided spring as stiff as the ballast under a sleeper's end, [`BALLAST`], and a pair of
//!   tangential rows on the friction circle at steel on stone, [`FRICTION`]. A flange that lands breaks into the
//!   sleeper and is not thrown back, so the bed is damped critically. The design has the wheelset's rigid body collide
//!   with the sleepers instead; a wheelset's body is a box or a cylinder standing for its mass, not its wheels' rims,
//!   so the rims are met here.
//! - **Left out:** the ballast ploughed and the sleepers broken, whose drag no source at hand gives a figure for, so a
//!   derailed vehicle here runs further than a real one.

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide, World};
use kn_units::Meters;

use super::prepare::{Under, idle};
use super::wheelset::{Patch, Rails, State, Wheelset};

/// The height of a rail, m: 60E1's 172 mm (EN 13674-1), the sleepers' top under the rails' datum.
const RAIL: f64 = 0.172;
/// How far a flange's tip reaches past the wheel's tread, m: S1002's 28 mm flange (EN 13715).
const FLANGE: f64 = 0.028;
/// The ballast's stiffness under one end of a sleeper, N/m: 25.5 MN/m (Kouroussis et al.'s track, as used in
/// arXiv 2301.01524, table 1).
const BALLAST: f64 = 25.5e6;
/// Its damping, N·s/m: critical for half a 22.5 t axle, EN 15528's category D, on that stiffness, `2 √(k m)`.
const CRUSH: f64 = 1.07e6;
/// Steel sliding on sleepers and stones: the friction `tracks.md` §4.2 gives a steel shoe on paving.
const FRICTION: f64 = 0.5;

impl Wheelset {
    /// Whether it has derailed: a flange has passed over its rail's crown, and its wheels run on the sleepers. It
    /// stays set.
    #[must_use]
    pub const fn derailed(&self) -> bool {
        self.derailed
    }

    /// Whether a wheel seated at `offsets` outward (left, right) is past its flange's crest.
    pub(super) fn past_crest(rails: &Rails<'_>, offsets: [f64; 2]) -> bool {
        rails.table.crest().is_some_and(|crest| offsets.iter().any(|o| *o >= crest.value()))
    }

    /// Sets the rows of a derailed wheelset: its wheels' flange tips on the bed under `u`, nothing on the rails.
    pub(super) fn prepare_derailed(&mut self, world: &mut World, rails: &Rails<'_>, u: &Under) -> bool {
        let Some(pose) = world.pose(self.axle.body) else { return false };
        let axle = pose.rotation * self.axle.axis;
        let left = if axle.dot(u.lateral) >= 0.0 { axle } else { -axle };
        // Down in the wheels' own plane, and the way they roll along the bed.
        let down = (left * u.up.dot(left) - u.up).try_normalize().unwrap_or(-u.up);
        let along = left.cross(u.up).try_normalize().unwrap_or(u.tangent);
        let along = if along.dot(u.tangent) >= 0.0 { along } else { -along };
        let across = u.up.cross(along).try_normalize().unwrap_or(u.lateral);
        let contact = rails.table.seat(Meters::new(0.0)).contact;
        let (radius, place) = (contact.radius.value() + FLANGE, contact.across.value());
        let mut ok = true;
        for (wheel, side) in self.wheels.iter_mut().zip([1.0, -1.0]) {
            let lever = left * (side * place) + down * radius;
            let sunk = -((pose.position + lever - u.point).dot(u.up) + RAIL);
            let [tread, flange] = &mut wheel.patches;
            let sides = |dir: DVec3| {
                [RowSide::Body { body: self.axle.body, force: dir, point: pose.position, moment: lever.cross(dir) }]
            };
            ok &= stand(world, tread, (lever, [u.up, along, across]), sunk, sides) && idle(world, flange);
        }
        ok
    }
}

/// One wheel's rows on the bed, its flange's tip `sunk` into it.
fn stand(
    world: &mut World,
    patch: &mut Patch,
    (lever, frame): (DVec3, [DVec3; 3]),
    sunk: f64,
    sides: impl Fn(DVec3) -> [RowSide; 1],
) -> bool {
    // Off the bed the wheel keeps no deflection.
    if patch.state.load <= 0.0 {
        patch.state = State::default();
    }
    let on = sunk > 0.0;
    let normal = ExternalKind::Compliant {
        stiffness: BALLAST,
        damping: if on { CRUSH } else { 0.0 },
        position: -sunk,
        least: 0.0,
        most: f64::INFINITY,
    };
    let cap = if on { FRICTION * patch.state.load } else { 0.0 };
    let [r_normal, r_along, r_across] = patch.rows;
    let slide =
        |deflection| ExternalKind::Series { stiffness: BALLAST, damping: 0.0, deflection, tread: 0.0, drift: 0.0, cap };
    let [bx, by] = patch.state.bend;
    (patch.state.lever, patch.state.frame) = (lever, frame);
    let [n, t, s] = frame;
    world.set_external_row_sides(r_normal, &sides(n))
        && world.set_external_row_sides(r_along, &sides(t))
        && world.set_external_row_sides(r_across, &sides(s))
        && world.set_external_row(r_normal, normal)
        && world.set_external_row(r_along, slide(bx))
        && world.set_external_row(r_across, slide(by))
}
