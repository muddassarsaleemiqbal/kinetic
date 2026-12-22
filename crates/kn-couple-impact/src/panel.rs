//! A panel that dents where it is struck and collides as it is dented (`damage-wear-impacts.md` §4): one face of a box
//! body, its deform cage ([`Cage`]) the body's skin in the world ([`World::set_skin`]).
//!
//! The solver stops a striker at the panel's face within a step. Its contact's work over that step, each point's
//! impulse times the mean of its closing speeds before and after (exact for one point, as `zone` has it), is what the
//! sheet gave way with: past what it springs back from, it goes into the panel's dent law at the points' centre of
//! push. The face the striker stood on is then the dent's floor, and it drops the dent's depth to it as a real one
//! comes to rest there. A load that only leans on the panel closes on nothing and does no work, so it dents nothing.
//!
//! What is past the panel's law is left out: a blow that tears the sheet is still stopped by it once, and falls through
//! after; and a slow press dents only as fast as the solver lets it sink, which is not at all: a crush row carries
//! one ([`crate::zone`]).

use kn_impact::{Cage, Panel};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, Shape, Skin, Touch, World};
use kn_units::{Joules, Meters, Pascals};

/// The cosine a contact's normal must have to the face's to be on the face: 60°.
const FACING: f64 = 0.5;

/// Every body's pose and motion before a step, to read the closing speeds of the contacts the step finds.
#[derive(Clone, Debug, Default)]
pub struct Before {
    /// By body, in their order.
    bodies: Vec<(BodyId, DVec3, DVec3, DVec3)>,
}

impl Before {
    /// Reads `world`, into the storage of the last.
    pub fn read(&mut self, world: &World) {
        self.bodies.clear();
        self.bodies.extend(world.bodies().filter_map(|b| {
            let (v, w) = world.velocity(b)?;
            Some((b, world.pose(b)?.position, v, w))
        }));
    }

    /// How fast `body`'s point at `at` moved.
    fn speed_at(&self, body: BodyId, at: DVec3) -> DVec3 {
        let found = self.bodies.binary_search_by(|b| b.0.cmp(&body)).ok().and_then(|i| self.bodies.get(i));
        found.map_or(DVec3::ZERO, |&(_, x, v, w)| v + w.cross(at - x))
    }
}

/// How fast `body`'s point at `at` moves now.
fn speed_at(world: &World, body: BodyId, at: DVec3) -> DVec3 {
    let (Some((v, w)), Some(pose)) = (world.velocity(body), world.pose(body)) else { return DVec3::ZERO };
    v + w.cross(at - pose.position)
}

/// A panel on a face of a box body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fascia {
    /// The body.
    pub body: BodyId,
    /// The sheet's dent law.
    pub panel: Panel,
    /// The work the sheet springs back from, J.
    pub springs: Joules,
    /// Its cage, in its own frame.
    pub cage: Cage,
    /// The plastic work it has taken, J.
    pub work: f64,
    /// The cage's frame in the body: its middle on the face, its z out of it.
    mount: Pose,
    /// The box's face behind, m along the panel's outward normal from the body's middle.
    back: f64,
}

impl Fascia {
    /// `panel` over the whole of the face of `body`'s box that looks nearest along `out` (its own axes), netted in
    /// `cells` across and down, with `clearance` to what stands behind it. `None` if the body is no box.
    #[must_use]
    pub fn on(
        world: &World,
        (body, out): (BodyId, DVec3),
        (panel, springs): (Panel, Joules),
        cells: (usize, usize),
        clearance: Meters,
    ) -> Option<Self> {
        let Shape::Box { half_extents: h } = world.shape(body)? else { return None };
        let a = out.abs();
        let axis = if a.x >= a.y && a.x >= a.z {
            DVec3::X
        } else if a.y >= a.z {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let out = if out.dot(axis) < 0.0 { -axis } else { axis };
        let turn = DQuat::from_rotation_arc(DVec3::Z, out);
        let across = |local: DVec3| 2.0 * (turn * local).abs().dot(h);
        let half = h.dot(axis);
        let cage = Cage::flat(across(DVec3::X), across(DVec3::Y), cells.0, cells.1, clearance.value());
        let mount = Pose::new(out * half, turn);
        Some(Self { body, panel, springs, cage, work: 0.0, mount, back: -half })
    }

    /// The panel's outward normal in the body's axes.
    fn out(&self) -> DVec3 {
        self.mount.rotation * DVec3::Z
    }

    /// Its torn triangles' corners as they stand, in the body's axes.
    pub fn torn(&self) -> impl Iterator<Item = [DVec3; 3]> + '_ {
        let at: Vec<DVec3> = self.cage.positions().iter().map(|&p| self.mount.transform_point(p)).collect();
        let corner = move |i: usize| at.get(i).copied().unwrap_or(DVec3::ZERO);
        self.cage.triangles().filter(|&(_, torn)| torn).map(move |(t, _)| t.map(&corner))
    }

    /// The step's blows, after it, `before` read before it: dents the cage and hands the world the face it has now.
    /// Gives the plastic work of the step.
    pub fn struck(&mut self, world: &mut World, before: &Before) -> Joules {
        let Some(pose) = world.pose(self.body) else { return Joules::new(0.0) };
        let mut touches = Vec::new();
        world.touches(self.body, &mut touches);
        let out = pose.rotation * self.out();
        touches.retain(|t| t.normal.dot(out) < -FACING);
        let h = world.settings().step.value();
        let mut total = 0.0;
        // One body's points are together, and one blow.
        for blow in touches.chunk_by(|a, b| a.other == b.other) {
            let (mut work, mut push, mut centre) = (0.0, 0.0, DVec3::ZERO);
            for t in blow {
                let force = t.force.dot(t.normal);
                if force > 0.0 {
                    work += force * h * 0.5 * (closing_before(before, self.body, t) + closing(world, self.body, t));
                    push += force;
                    centre += t.at * force;
                }
            }
            let plastic = work - self.springs.value();
            if push > 0.0 && plastic > 0.0 {
                let local = self.mount.inverse().transform_point(pose.inverse().transform_point(centre / push));
                self.cage.strike(&self.panel, DVec3::new(local.x, local.y, 0.0), Joules::new(plastic));
                total += plastic;
            }
        }
        self.work += total;
        if self.cage.moved() || total > 0.0 {
            self.dress(world);
        }
        Joules::new(total)
    }

    /// A slam of `pressure` over the triangle `corners` (world axes) of the hull this panel plates, `work` behind it: each bay
    /// of the plate under it, its frames twice the panel's reach apart, bows as far as its own stretch and that work let it
    /// ([`Cage::press`]). Gives the plastic work it took.
    pub fn slammed(&mut self, world: &mut World, corners: [DVec3; 3], pressure: Pascals, work: Joules) -> Joules {
        let (Some(pose), Some(Shape::Box { half_extents: h })) = (world.pose(self.body), world.shape(self.body)) else {
            return Joules::new(0.0);
        };
        let (h, back) = (h, pose.compose(&self.mount).inverse());
        let [a, b, c] = corners.map(|p| back.transform_point(p));
        let area = 0.5 * (b - a).cross(c - a).length();
        let bay = 2.0 * self.panel.reach.value();
        if area <= 0.0 || bay <= 0.0 {
            return Joules::new(0.0);
        }
        let turn = self.mount.rotation;
        let half = [DVec3::X, DVec3::Y].map(|local| (turn * local).abs().dot(h));
        let middles = half.map(|half| {
            let count = det::max((2.0 * half / bay).round(), 1.0);
            let step = 2.0 * half / count;
            core::iter::successors(Some(0.5 * step - half), move |x| Some(x + step)).take_while(move |x| *x < half)
        });
        let [across, down] = middles;
        let mut taken = 0.0;
        for y in down {
            for x in across.clone() {
                if within([a, b, c], x, y) {
                    let at = DVec3::new(x, y, 0.0);
                    taken += self.cage.press(&self.panel, at, pressure, work.value() / area).value();
                }
            }
        }
        self.work += taken;
        if self.cage.moved() {
            self.dress(world);
        }
        Joules::new(taken)
    }

    /// Hands the world the panel's face as the cage has it, torn triangles left open. Does nothing where no triangle is
    /// left, for the caller to take the body away.
    pub fn dress(&mut self, world: &mut World) {
        let mount = self.mount;
        let at: Vec<DVec3> = self.cage.sync().iter().map(|&p| mount.transform_point(p)).collect();
        let whole: Vec<[usize; 3]> = self.cage.triangles().filter(|&(_, torn)| !torn).map(|(t, _)| t).collect();
        if let Some(skin) = Skin::over(&at, &whole, self.out(), self.back) {
            world.set_skin(self.body, Some(skin));
        }
    }
}

/// Whether `(x, y)` lies in the triangle seen along z. A point on an edge two triangles share is in one of them only: the
/// one whose edge, taken round it to the left, goes up, or level and back.
fn within([a, b, c]: [DVec3; 3], x: f64, y: f64) -> bool {
    let turned = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    let round = if turned < 0.0 { [a, c, b] } else { [a, b, c] };
    let [a, b, c] = round;
    [(a, b), (b, c), (c, a)].into_iter().all(|(p, q)| {
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        let side = dx * (y - p.y) - dy * (x - p.x);
        // A mapped edge is off its place by a rounding.
        let level = 1e-9 * (dx * dx + dy * dy);
        side > level || (side >= -level && (dy > 0.0 || (dy == 0.0 && dx < 0.0)))
    })
}

/// How fast the other body closed on `body` at `t` before the step, m/s.
fn closing_before(before: &Before, body: BodyId, t: &Touch) -> f64 {
    (before.speed_at(t.other, t.at) - before.speed_at(body, t.at)).dot(t.normal)
}

/// How fast it closes now, m/s.
fn closing(world: &World, body: BodyId, t: &Touch) -> f64 {
    (speed_at(world, t.other, t.at) - speed_at(world, body, t.at)).dot(t.normal)
}

#[cfg(test)]
mod tests;
