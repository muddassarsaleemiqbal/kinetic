//! A derailed wheelset (`rail.md` §4.1's `WheelsetState::Derailed`): once a wheel has climbed its flange past the top
//! of its rail, the rails hold it no more, and its wheels run on the sleepers the rail stood on.
//!
//! - **When:** a wheel seated further out than the contact table's crest ([`kn_rail::table::ContactTable::crest`]), the
//!   offset at which its flange's tip stands on the rail's crown (or its 30 mm end, the tip then level on the crown), has nothing left to climb: the next bit of travel
//!   drops it over the far side, and the other wheel into the four-foot. The wheelset is derailed from then on; putting
//!   it back on its rails is a recovery crane's work, a new [`Wheelset`].
//! - **On the sleepers:** each wheel stands on its flange's tip on the sleepers, one rail's height, [`RAIL`], under the
//!   rails' datum: a one-sided spring as stiff as the ballast under a sleeper's end, [`BALLAST`], and a pair of
//!   tangential rows on the friction circle at steel on stone, [`FRICTION`]. Between two sleepers it sinks until it lies
//!   on their edges, and it strikes the next one's edge and climbs it: what it loses there, a rimless wheel's loss at
//!   its next spoke, is most of what stops a derailed vehicle. A flange that lands breaks into the
//!   sleeper and is not thrown back, so the bed is damped critically. The design has the wheelset's rigid body collide
//!   with the sleepers instead; a wheelset's body is a box or a cylinder standing for its mass, not its wheels' rims,
//!   so the rims are met here.
//! - **Left out:** the ballast ploughed between the sleepers, which bears about a kilonewton under a flange's tip beside
//!   the tens a wheel carries, and the sleepers broken and shoved along, whose drag no source at hand gives a figure
//!   for, so a derailed vehicle here may still run further than a real one.

use kn_math::DVec3;
use kn_physics::{Burden, ExternalKind, RowSide};
use kn_units::Meters;
use libm::{hypot, sqrt};

use super::prepare::{Under, idle};
use super::wheelset::{Patch, Rails, State, Wheelset};

/// The height of a rail, m: 60E1's 172 mm (EN 13674-1), the sleepers' top under the rails' datum.
pub(super) const RAIL: f64 = 0.172;
/// How far a flange's tip reaches past the wheel's tread, m: S1002's 28 mm flange (EN 13715).
const FLANGE: f64 = 0.028;
/// The sleepers' spacing along the track, middle to middle, and a sleeper's breadth, m: 0.6 m on main lines, and a wooden
/// sleeper's 260 mm (EN 13145).
pub(super) const SPACING: f64 = 0.6;
pub(super) const SLEEPER: f64 = 0.26;
/// The ballast's stiffness under one end of a sleeper, N/m: 25.5 MN/m (Kouroussis et al.'s track, as used in
/// arXiv 2301.01524, table 1).
pub(super) const BALLAST: f64 = 25.5e6;
/// Its damping, N·s/m: critical for half a 22.5 t axle, EN 15528's category D, on that stiffness, `2 √(k m)`.
pub(super) const CRUSH: f64 = 1.07e6;
/// What a sleeper's concrete bears under a flange's tip, Pa: C50/60's own strength (EN 1992-1-1, Table 3.1), with none of
/// the help of concrete round it, for a wheel cuts it at its edge; and the tip's width, m.
const BEARS: f64 = 50.0e6;
const TIP: f64 = 0.030;
/// Steel sliding on sleepers and stones: the friction `tracks.md` §4.2 gives a steel shoe on paving.
pub(super) const FRICTION: f64 = 0.5;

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
    pub(super) fn prepare_derailed(&mut self, world: &mut impl Burden, rails: &Rails<'_>, u: &Under) -> bool {
        let Some(pose) = world.pose(self.axle.body) else { return false };
        let axle = pose.rotation * self.axle.axis;
        let left = if axle.dot(u.lateral) >= 0.0 { axle } else { -axle };
        // Down in the wheels' own plane, and the way they roll along the bed.
        let down = (left * u.up.dot(left) - u.up).try_normalize().unwrap_or(-u.up);
        let along = left.cross(u.up).try_normalize().unwrap_or(u.tangent);
        let along = if along.dot(u.tangent) >= 0.0 { along } else { -along };
        let contact = rails.table.seat(Meters::new(0.0)).contact;
        let (radius, place) = (contact.radius.value() + FLANGE, contact.across.value());
        let mut ok = true;
        for (wheel, side) in self.wheels.iter_mut().zip([1.0, -1.0]) {
            let arm = left * (side * place);
            let centre = pose.position + arm - u.point;
            let station = self.cursor.station.value() + centre.dot(u.tangent);
            let on = sleeper(station, centre.dot(u.up) + RAIL, radius);
            // Over a sleeper it stands on its lowest steel; at an edge, on the steel nearest the edge.
            let (down, n) = match on {
                Some(Edge { ahead, below }) => {
                    let to = u.tangent * ahead - u.up * below;
                    let to = (to - left * to.dot(left)).try_normalize().unwrap_or(down);
                    (to, -to)
                }
                None => (down, u.up),
            };
            let along = left.cross(n).try_normalize().unwrap_or(along);
            let along = if along.dot(u.tangent) >= 0.0 { along } else { -along };
            let across = n.cross(along).try_normalize().unwrap_or(u.lateral);
            let lever = arm + down * radius;
            let sunk = match on {
                Some(Edge { ahead, below }) => radius - hypot(ahead, below),
                None => -((pose.position + lever - u.point).dot(u.up) + RAIL),
            };
            let [tread, flange] = &mut wheel.patches;
            let sides = |dir: DVec3| {
                [RowSide::Body { body: self.axle.body, force: dir, point: pose.position, moment: lever.cross(dir) }]
            };
            ok &=
                stand(world, tread, (lever, [n, along, across]), (sunk, radius, on.is_some(), nearest(station)), sides)
                    && idle(world, flange);
        }
        ok
    }
}

/// A sleeper's edge under a wheel: how far ahead of its axle along the track, and how far below.
struct Edge {
    ahead: f64,
    below: f64,
}

/// Which sleeper lies nearest `station`, counted from the edge's start.
fn nearest(station: f64) -> f64 {
    libm::floor(station / SPACING + 0.5)
}

/// The sleeper's edge nearest a wheel's rim, of a wheel of `radius` at `station`, its axle `height` over the sleepers'
/// tops; `None` where it is over a sleeper's top. The sleepers lie evenly from the edge's start.
fn sleeper(station: f64, height: f64, radius: f64) -> Option<Edge> {
    let from = station - SPACING * nearest(station);
    let gap = SPACING - SLEEPER;
    if from.abs() <= 0.5 * SLEEPER || height <= 0.0 || height > radius + gap {
        return None;
    }
    // The nearer of the two edges it lies between.
    let ahead = if from > 0.0 { 0.5 * SLEEPER - from } else { -0.5 * SLEEPER - from };
    Some(Edge { ahead, below: height })
}

/// One wheel's rows on the bed, its flange's tip `sunk` into it on a wheel of `radius` there, at a sleeper's `edge` or on
/// its top, `which` sleeper that is. What the concrete bears grows with the tip's length in it, `√(2 r z)` either way from its lowest steel, and
/// what is crushed stays crushed until the wheel leaves the sleeper: struck at speed, an edge is cut through and throws
/// the wheel hardly up.
fn stand(
    world: &mut impl Burden,
    patch: &mut Patch,
    (lever, frame): (DVec3, [DVec3; 3]),
    (sunk, radius, edge, which): (f64, f64, bool, f64),
    sides: impl Fn(DVec3) -> [RowSide; 1],
) -> bool {
    // Off the bed the wheel keeps no deflection, but what it has cut out stays out: over that it bears nothing for a while.
    if patch.state.load <= 0.0 {
        let State { cut, sleeper, .. } = patch.state;
        patch.state = State { cut, sleeper, ..State::default() };
    }
    // Another sleeper than the last step's is whole.
    if patch.state.sleeper != which || sunk <= 0.0 {
        (patch.state.cut, patch.state.sleeper) = (0.0, which);
    }
    let on = sunk > 0.0;
    let long = sqrt(2.0 * radius * sunk.max(0.0)) * if edge { 1.0 } else { 2.0 };
    let most = BEARS * TIP * long;
    patch.state.cut = patch.state.cut.max(sunk - most / BALLAST);
    let sunk = sunk - patch.state.cut;
    let normal = ExternalKind::Compliant {
        stiffness: BALLAST,
        damping: if on { CRUSH } else { 0.0 },
        position: -sunk,
        least: 0.0,
        most: if on { most } else { f64::INFINITY },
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
