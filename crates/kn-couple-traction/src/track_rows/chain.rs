//! A crawler track as its real link chain (`tracks.md` §2's full detail; plan 1.14): every link a body on its pin
//! joints, the chain closed round a toothed sprocket, an idler on its recoil spring and flanged rollers, its shoes on
//! the terrain's ground.
//!
//! The links hang on their pins as one tree, solved without stretch, and the pin that closes the loop is two rows, along
//! the last link and out from it: a loop joint of its own would hold the pin's side and its two tilts as well, which the
//! other pins, all parallel, hold already, and three rows held twice share any force between them.
//!
//! Nothing of the belt is imposed. The links are laid round the running gear once
//! ([`kn_track::running::link_pins`]), and from then on their tension, sag, chordal ripple and roller loads, the ground
//! pressure's peaks under the rollers and the compaction's drag come out of these contacts, each a one-sided row along
//! the place's own normal ([`kn_track::running::Sprocket`], [`kn_track::running::Tread`]):
//! - **Bush in gullet**: a link's rear bush against the two sides of the gullet nearest it, and the sprocket's face
//!   between the rails to the side.
//! - **Rail on wheel**: each of a link's two rails on an idler's or a roller's tread and against its flange, which holds
//!   it by its slope and lets it go over its top; and the wheel's bearing's drag along the rail. The rollers turn with
//!   the rail over them and carry no body of their own: a 30 kg roller's rim moves with the chain, and what its bearing
//!   takes is the drag.
//! - **Shoe on ground**: the shoe is a rigid plate on the soil, its load on four rows, one at the middle of each quarter
//!   of its face, each yielding with the soil under it, and shears it along and across, by
//!   the same laws as the analytic tier's stations (`super::prepare`, `super::ground`), its shear and its sheared travel
//!   its own from touchdown to lift-off. The track pays the ground's compaction as the rollers climb the links from the
//!   rut's floor toward the ground ahead, so no row of its own stands for it.
//!
//! Steel on steel is a line contact, `δ = (P / π E* l) (2 ln(4R / a) − 1)` (Johnson, *Contact Mechanics*, 1985, §5.6),
//! stiffer than anything else in the machine: one stiffness at a roller's working load serves them all.

mod build;
mod finish;
mod gear;
mod mesh;
mod shoes;
mod switch;
#[cfg(test)]
mod tests;

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointId, RowSide, World};
use kn_terrain_world::World as Ground;
use kn_track::running::{Sprocket, Tread};
use kn_track::shoe::Plate;
use kn_units::NewtonMeters;

use super::crawler::State;
use super::ground::Found;
pub use gear::{Chain, Link, Mount, Roller, pin_drag};

/// How near a contact is set as a row before it touches, m: further than the chain moves in a step.
const NEAR: f64 = 0.03;

/// A contact's row, in the world while the contact is near.
type Row = Option<ExternalRowId>;

/// Sets `row` on `sides` holding `kind`, new in the world if it was out of it; the bodies of one that is in stay the
/// same. False where the world refuses it.
fn place(world: &mut World, row: &mut Row, sides: &[RowSide], kind: ExternalKind) -> bool {
    if let Some(row) = *row {
        return world.set_external_row_sides(row, sides) && world.set_external_row(row, kind);
    }
    *row = world.add_external_row(sides, kind).ok();
    row.is_some()
}

/// Takes `rows` out of the world until their contacts are near again.
fn clear<'a>(world: &mut World, rows: impl IntoIterator<Item = &'a mut Row>) {
    for row in rows.into_iter().filter_map(Option::take) {
        world.remove_external_row(row);
    }
}

/// A place for a bush in the sprocket: its rows on the gullet's two sides and to the side.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Bush {
    link: Option<usize>,
    rows: [Row; 3],
}

/// The sprocket and its places.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Seat {
    teeth: Sprocket,
    bushes: Vec<Bush>,
}

/// A wheel's body (the idler's own, or the frame a roller is bolted to), its centre in that body and its tread.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Wheel {
    body: BodyId,
    at: DVec3,
    tread: Tread,
    drag: f64,
}

/// A place for a link on a wheel: its two rails' rows on the tread and on the flanges, its drag's, and the load its
/// treads carried over the last step.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Rail {
    link: Option<usize>,
    treads: [Row; 2],
    flanges: [Row; 2],
    drag: Row,
    load: f64,
    /// The overlap with the tread the chain was laid with there, still let stand, m; `None` before the link's first
    /// step on the wheel.
    laid: Option<f64>,
}

/// A wheel and its places.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Riding {
    wheel: Wheel,
    slots: Vec<Rail>,
}

/// A place for a shoe on the ground: its rows (the load on each quarter of its face; along and across), the shoe's
/// state and what the ground answered it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Grounded {
    link: Option<usize>,
    loads: [Row; 4],
    shear: [Row; 2],
    state: State,
    found: Option<Found>,
    /// Its slip over the ground at the last step's end, forward and to the right, m/s.
    rate: [f64; 2],
    /// The upward part of its ground's normal.
    up: f64,
    /// The soil under each quarter of its face.
    floors: [Floor; 4],
    /// The print it would leave if it lifted off now; `None` before it has carried anything.
    print: Option<Print>,
    /// How far it has slid to the side since its last print, m.
    slid: f64,
}

/// The soil under a quarter of a shoe's face, which the shoe carries with it from touchdown to lift-off: the ground's
/// own cells, 0.125 m across, hold one height each, and a link 0.19 m long that tilts on its pins presses its two ends
/// to two depths.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Floor {
    /// The virgin ground's height over the quarter's middle, m.
    datum: f64,
    /// How deep under it the shoe has pressed the soil for good there; `None` before it has touched it.
    pressed: Option<f64>,
    /// The gap from the shoe to that floor along the ground's normal as the step starts, m, and the most the soil
    /// carries the quarter with, N.
    gap: f64,
    cap: f64,
}

/// What a shoe leaves where it lifts off: the ground's last answer to it, its middle on the floor it pressed, and that
/// floor's normal.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Print {
    found: Found,
    at: DVec3,
    normal: DVec3,
}

/// A track of links on its running gear and on the terrain's ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LinkTrack {
    mount: Mount,
    link: Link,
    plate: Plate,
    sprocket: Seat,
    /// The links clockwise round the loop, the pin at each one's front but the last's, and the rows along and out from
    /// the last link that stand for its pin.
    links: Vec<BodyId>,
    joints: Vec<JointId>,
    closing: [Row; 2],
    /// The idler, the carrier rollers, then the rollers on the ground run.
    wheels: Vec<Riding>,
    idler: (BodyId, JointId),
    ground: Vec<Grounded>,
    /// The prints of the shoes that have lifted off since the terrain's last commits.
    prints: Vec<Print>,
    /// The sprocket's travel brake.
    hub: ExternalRowId,
    brake: f64,
    id: u32,
    sub: u32,
}

impl LinkTrack {
    /// Sets the travel brake's torque on the sprocket from the next step on.
    pub fn set_brake(&mut self, torque: NewtonMeters) {
        let torque = torque.value().abs();
        self.brake = if torque.is_finite() { torque } else { 0.0 };
    }

    /// Its links, clockwise round the loop seen with the front to the right.
    #[must_use]
    pub fn links(&self) -> &[BodyId] {
        &self.links
    }

    /// The pin at each link's front, but the last link's, which closes the loop by its rows.
    #[must_use]
    pub fn pins(&self) -> &[JointId] {
        &self.joints
    }

    /// The idler and its slider on the frame.
    #[must_use]
    pub const fn idler(&self) -> (BodyId, JointId) {
        self.idler
    }

    /// Sets every row for the coming step: the chain on its running gear, and its shoes on `ground`. False where a part
    /// is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let held = ExternalKind::Bounded { cap: self.brake, slope: 0.0, rate: 0.0 };
        world.set_external_row(self.hub, held)
            && self.mesh(world).is_some_and(|ok| ok)
            && self.shoes(world, ground).is_some_and(|ok| ok)
    }
}

/// Gives each of the `wanted` links a place among the `slots` whose links `of` reads: a link keeps the place it has, a
/// place whose link is no longer wanted is free, and a new link takes a free one. Calls `freed` on every place that
/// loses its link.
fn assign<T>(
    slots: &mut [T],
    wanted: &[usize],
    of: impl Fn(&mut T) -> &mut Option<usize>,
    mut freed: impl FnMut(&mut T),
) {
    for slot in slots.iter_mut() {
        if of(slot).is_some_and(|l| !wanted.contains(&l)) {
            *of(slot) = None;
            freed(slot);
        }
    }
    for &link in wanted {
        if slots.iter_mut().any(|s| *of(s) == Some(link)) {
            continue;
        }
        if let Some(slot) = slots.iter_mut().find_map(|s| of(s).is_none().then_some(s)) {
            *of(slot) = Some(link);
        }
    }
}
