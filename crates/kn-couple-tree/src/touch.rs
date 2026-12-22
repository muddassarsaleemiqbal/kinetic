//! What runs into a standing stem: a crush row between it and the stem, its force the most the stem bears there and its stroke the
//! work its wood takes to break (`kn_tree::Stem::blow`). The stem is found by rays out of its axis, level and all round, at the
//! heights things have their fronts.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, Face, RowSide, World};
use kn_tree::Stem;
use kn_units::{Meters, Newtons};

use crate::raise::Raised;

/// How near a body comes before a tree is raised for it, m, and how much sooner for each m/s it goes, s.
const NEAR: f64 = 1.5;
const AHEAD: f64 = 0.1;
/// The heights a stem is looked round at, m, and the ways out of it.
const HEIGHTS: [f64; 10] = [0.2, 0.4, 0.6, 0.8, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0];
const WAYS: u32 = 16;
/// The most of those heights' spacing, m, how often it is halved to find the nearest, and the farthest a body's face is looked for.
const SPACING: f64 = 0.5;
const HALVINGS: u32 = 7;
const REACH: f64 = 10.0;
/// A row holds as much as it can from this share of its cap on.
const FULL: f64 = 0.999;

/// A body that could run into a tree.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mover {
    /// It.
    pub body: BodyId,
    /// What folds before the tree does where that is the weaker, a vehicle's front: the force it folds at and how far it can. A
    /// body with none is as hard as steel.
    pub front: Option<(Newtons, Meters)>,
}

impl Mover {
    /// A body that nothing folds on.
    #[must_use]
    pub const fn hard(body: BodyId) -> Self {
        Self { body, front: None }
    }
}

/// A body against a stem.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Touch {
    /// The body.
    pub body: BodyId,
    pub row: ExternalRowId,
    /// The way out of the stem to it.
    pub way: DVec3,
    /// How high over the foot it meets the stem, m.
    pub up: f64,
    /// The most the stem pushes back with there, N, how far it gives before it breaks, m, and how far it has.
    pub cap: f64,
    pub gives: f64,
    pub given: f64,
    /// How far the body's own front has folded on it, m, and whether that is what gives.
    pub folded: f64,
    pub folds: bool,
}

/// Where a body meets a stem.
struct Met {
    /// How high over its foot, and where, on the body.
    up: f64,
    at: DVec3,
    /// The way out of the stem, square to the body's face, and the room left between.
    way: DVec3,
    gap: f64,
}

/// Half the diagonal of a body's bounds, m.
fn reach(world: &World, body: BodyId) -> f64 {
    world.shape(body).map_or(0.0, |s| s.local_half_extents().length())
}

/// Whether `body` is near a tree at `foot`, or will be soon.
pub(crate) fn near(world: &World, body: BodyId, foot: DVec3) -> bool {
    let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) else { return false };
    let off = pose.position - foot;
    let room = NEAR + AHEAD * v.length() + reach(world, body);
    // It goes towards the tree or stands by it, and is not up in its crown.
    det::hypot(off.x, off.z) < room && off.y < room + HEIGHTS.last().copied().unwrap_or(0.0)
}

/// A stem as it stands: from its foot along its way up.
#[derive(Clone, Copy)]
struct Axis<'a> {
    stem: &'a Stem,
    foot: DVec3,
    up: DVec3,
}

/// Where `body`'s face stands from the axis `high` over the foot, looked for along `ray`, a level way out of it, from `back`
/// behind it on: what has crushed its way into the stem is past its axis.
fn faced(face: &Face, axis: Axis<'_>, high: f64, (ray, back): (DVec3, f64)) -> Option<Met> {
    let from = axis.foot + axis.up * high;
    let (at, out) = face.met(from - ray * back, from + ray * (NEAR + 2.0 * REACH))?;
    // Square off the face, level: a sloping bonnet pushes the stem aside and not down.
    let way = -DVec3::new(out.x, 0.0, out.z);
    let length = way.length();
    if length < 0.3 {
        return None;
    }
    let way = way / length;
    let gap = (at - from).dot(way) - 0.5 * axis.stem.width(Meters::new(high)).value();
    Some(Met { up: high, at, way, gap })
}

/// Where `body` stands nearest the stem, if it is within reach of it; `into` is the way it went and how far, where it has
/// begun to crush it.
fn met(world: &World, body: BodyId, axis: Axis<'_>, into: Option<(DVec3, f64)>) -> Option<Met> {
    let face = world.face(body)?;
    let back = |ray: DVec3| into.map_or(0.0, |(way, given)| if way.dot(ray) > 0.5 { given } else { 0.0 });
    let mut best: Option<Met> = None;
    let mut look = |high: f64, ray: DVec3| {
        let found = faced(&face, axis, high, (ray, back(ray)));
        if let Some(found) = found.filter(|f| best.as_ref().is_none_or(|b| f.gap < b.gap)) {
            best = Some(found);
        }
        best.as_ref().map(|b| (b.up, b.way))
    };
    let tallest = 0.9 * axis.stem.height.value();
    let mut nearest = None;
    for high in HEIGHTS.into_iter().filter(|&h| h < tallest) {
        for n in 0..WAYS {
            let (sin, cos) = det::sin_cos(core::f64::consts::TAU * f64::from(n) / f64::from(WAYS));
            nearest = look(high, DVec3::new(cos, 0.0, sin));
        }
    }
    // Then closer in, up and down the stem from the best: a round bar comes nearest between two of those heights.
    let mut apart = 0.5 * SPACING;
    for _ in 0..HALVINGS {
        let (high, way) = nearest?;
        look(high + apart, way);
        nearest = look(high - apart, way);
        apart *= 0.5;
    }
    best.filter(|b| b.gap < NEAR)
}

impl Raised {
    /// Sets the rows between the stem and what of `movers` is near it. False where the world refused one.
    pub(crate) fn meet(&mut self, world: &mut World, (stem, foot): (&Stem, DVec3), movers: &[Mover]) -> bool {
        let up = world.pose(self.body).map_or(DVec3::Y, |p| p.rotation * (self.axes.rotation * DVec3::Y));
        let axis = Axis { stem, foot, up };
        let mut fine = true;
        let mut touches = Vec::with_capacity(self.touches.len());
        for &Mover { body, front } in movers.iter().filter(|m| m.body != self.body) {
            let old = self.touches.iter().position(|t| t.body == body).map(|n| self.touches.swap_remove(n));
            let sunk = old.map_or(0.0, |t| t.given + t.folded);
            let into = old.filter(|_| sunk > 0.0).map(|t| (t.way, sunk));
            let found = near(world, body, foot).then(|| met(world, body, axis, into)).flatten();
            let Some(met) = found else {
                if let Some(old) = old {
                    let _ = world.remove_external_row(old.row);
                }
                continue;
            };
            // The wood gives where it was first struck, though what struck it slides up or down.
            let up = old.filter(|t| t.given > 0.0).map_or(met.up, |t| t.up);
            let (cap, gives) = stem.blow(Meters::new(up));
            let (cap, gives) = (cap.value(), gives.value());
            let (given, folded) = old.map_or((0.0, 0.0), |t| (t.given, t.folded));
            // Whichever is weaker gives: the vehicle's front, while it has any left to fold, or the wood.
            let (bears, room) = front.map_or((f64::MAX, 0.0), |(force, far)| (force.value(), far.value() - folded));
            let folds = bears < cap && room > 0.0;
            let (cap, left) = if folds { (bears, room) } else { (cap, det::max(gives - given, 0.0)) };
            let sides = [
                RowSide::Body { body, force: met.way, point: met.at, moment: DVec3::ZERO },
                RowSide::Body { body: self.body, force: -met.way, point: met.at, moment: DVec3::ZERO },
            ];
            let kind = ExternalKind::Crush { gap: met.gap + sunk, cap, stroke: left + 1.0 };
            let row = match old {
                Some(t) => {
                    fine &= world.set_external_row_sides(t.row, &sides) && world.set_external_row(t.row, kind);
                    Some(t.row)
                }
                None => world.add_external_row(&sides, kind).ok(),
            };
            fine &= row.is_some();
            touches.extend(row.map(|row| Touch { body, row, way: met.way, up, cap, gives, given, folded, folds }));
        }
        self.let_go(world);
        self.touches = touches;
        fine
    }

    /// Takes the rows of its touches away.
    pub(crate) fn let_go(&mut self, world: &mut World) {
        for touch in self.touches.drain(..) {
            let _ = world.remove_external_row(touch.row);
        }
    }

    /// Counts what each blow has done, and where the stem broke, m over its foot, if one did.
    pub(crate) fn struck(&mut self, world: &World, stem: &Stem) -> Option<Meters> {
        let h = world.settings().step.value();
        let mut broke = None;
        for touch in &mut self.touches {
            let (Some(force), Some(rate)) = (world.external_row_force(touch.row), world.external_row_rate(touch.row))
            else {
                continue;
            };
            if force >= FULL * touch.cap && rate < 0.0 {
                let more = -rate * h;
                if touch.folds { touch.folded += more } else { touch.given += more }
            }
            if touch.given >= touch.gives {
                broke = Some(stem.breaks(Meters::new(touch.up)).0);
            }
        }
        broke
    }

    /// Where what leans on it pushes, by the middle of their pushes, if any does.
    pub(crate) fn lever(&self, world: &World) -> Option<Meters> {
        let (mut moment, mut push) = (0.0, 0.0);
        for touch in &self.touches {
            let force = world.external_row_force(touch.row).unwrap_or(0.0);
            (moment, push) = (moment + force * touch.up, push + force);
        }
        (push > 0.0).then(|| Meters::new(moment / push))
    }
}
