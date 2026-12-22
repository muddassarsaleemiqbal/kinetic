//! Shoring on a body: sheet piles, a trench box or a retaining wall in the ground (`terrain.md` §4.3, "Supports stop
//! it"). The ground sees its plates ([`kn_terrain_world::Shore`]) and its faces do not cave across them; the body carries
//! what the soil behind and in front of them presses.
//!
//! - **The soil's push.** Each plate is read in a grid over its length and depth. On each side, `z` under the ground's
//!   surface there, the soil presses between Rankine's active pressure `K_a (γ z + q) − 2 c √K_a` (none in the depth a
//!   cohesive soil stands by itself) and his passive `K_p (γ z + q) + 2 c √K_p`, with
//!   `K_a = tan²(45° − φ/2) = 1 / K_p` (Rankine 1857; Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, ch. 13).
//! - **How far it has moved** decides where between: at rest (Jaky's `1 − sin φ`) where it was set, active once it has
//!   gone a thousandth of its depth away from the soil and passive a fiftieth of it into it (Das 2010, table 13.1's
//!   ranges for dense and loose soil), in straight lines. So a plate gives until the two sides balance, and a box
//!   between two faces is pressed by both, its struts by what is left between them.
//! - **What stands behind** presses through the soil: a load `P` over a square `b` broad is spread one across to two
//!   down, `P / (b + z)²` at a depth `z` under it, on the plate within that spread (Das, *Principles of Foundation
//!   Engineering*, 7th ed., 2010, §5.6).
//! - **Damped** where each point moves, a tenth of critical against the body's mass for the soil's own rubbing and three
//!   quarters of a step more for the step's lag, since a force held through a step on a spring feeds it (`½ K h` of
//!   negative damping). And no stiffer than a step can follow: a sheet so light for the soil on it that it would ring faster than the step goes further to bring the soil
//!   to the same pressures.
//!
//! Left out: friction up and down the plate, water behind it, and its own bending, which is its structure's.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{Bearing, CELL, CellPos, GRAVITY, Shore, UNIT, World as Ground};
use kn_units::{Meters, Pascals, Radians};

/// How far apart a plate is read, m: two cells along it, one deep.
const ALONG: f64 = 0.25;
/// See [`ALONG`].
const DEEP: f64 = 0.125;
/// How far a plate goes, over the depth of soil on it, to bring that soil to its active and its passive state.
const ACTIVE: f64 = 1e-3;
/// See [`ACTIVE`].
const PASSIVE: f64 = 0.02;
/// The most of the body's mass over a step squared that the soil's springs come to together.
const FOLLOWED: f64 = 0.25;
/// The least depth of soil those are taken over, m.
const SHALLOW: f64 = 0.5;

/// A flat plate on a body, body axes: from one end of its top edge to the other, and down to its foot.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plate {
    /// The ends of its top edge.
    pub top: [DVec3; 2],
    /// From its top edge down to its foot.
    pub down: DVec3,
}

/// The shoring a body holds.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shoring {
    /// The body.
    pub body: BodyId,
    plates: Vec<Plate>,
    /// The body's mass the soil's springs are damped against, kg.
    mass: f64,
    /// Where each plate's points stood when the soil was put against them, world: along it, then down it.
    set: Vec<Vec<DVec3>>,
    /// What the soil pressed on each plate over the last step, both sides together, world, N.
    pressed: Vec<DVec3>,
}

/// A plate as it stands, world: a corner of its top edge, its edges and its normal.
struct Standing {
    corner: DVec3,
    long: DVec3,
    down: DVec3,
    normal: DVec3,
}

/// Rankine's coefficients of a soil: active, at rest and passive, and its cohesion.
struct Rankine {
    active: f64,
    rest: f64,
    passive: f64,
    cohesion: f64,
    unit_weight: f64,
}

impl Rankine {
    /// `kind`'s, holding together with `cohesion` and `friction`.
    fn new(kind: SoilKind, (cohesion, friction): (Pascals, Radians)) -> Self {
        let sin = libm::sin(friction.value());
        let active = (1.0 - sin) / (1.0 + sin);
        Self {
            active,
            rest: 1.0 - sin,
            passive: 1.0 / active,
            cohesion: cohesion.value(),
            unit_weight: kind.params().bank_density.value() * GRAVITY,
        }
    }

    /// The pressures under `over` (the soil's weight and the loads on it, Pa): active, at rest and passive.
    fn states(&self, over: f64) -> [f64; 3] {
        let root = det::sqrt(self.active);
        let active = det::max(self.active * over - 2.0 * self.cohesion * root, 0.0);
        let passive = self.passive * over + 2.0 * self.cohesion / root;
        [active, det::clamp(self.rest * over, active, passive), passive]
    }
}

/// The pressure between a soil's `states` with the plate gone `into` it by that share of its depth.
fn between([active, rest, passive]: [f64; 3], into: f64) -> f64 {
    if into < 0.0 {
        rest + (rest - active) * det::max(into / ACTIVE, -1.0)
    } else {
        rest + (passive - rest) * det::min(into / PASSIVE, 1.0)
    }
}

/// The fastest that rises with the share.
fn steepest([active, rest, passive]: [f64; 3]) -> f64 {
    det::max((rest - active) / ACTIVE, (passive - rest) / PASSIVE)
}

/// The soil on one side of one point of a plate.
struct Beside {
    plate: usize,
    at: DVec3,
    /// Out of the plate into this soil.
    out: DVec3,
    area: f64,
    /// How far the plate has gone into it, over its depth, and that depth, m.
    into: f64,
    span: f64,
    states: [f64; 3],
}

/// How many pieces of `each` a length is read in.
fn steps(length: f64, each: f64) -> u32 {
    let mut n = 1;
    while f64::from(n) * each < length && n < 256 {
        n += 1;
    }
    n
}

impl Shoring {
    /// The shoring of `body` with `plates`, the soil put against them as they stand in `world`. `None` for a body the
    /// world does not have, a static one, or a plate with no size.
    #[must_use]
    pub fn new(world: &World, body: BodyId, plates: Vec<Plate>) -> Option<Self> {
        let mass = world.moving_mass(body)?.value();
        let mut out = Self { body, plates, mass, set: Vec::new(), pressed: Vec::new() };
        let standing: Vec<Standing> = out.standing(world)?;
        out.set = standing.iter().map(|s| s.points().collect()).collect();
        out.pressed = vec![DVec3::ZERO; standing.len()];
        Some(out)
    }

    fn standing(&self, world: &World) -> Option<Vec<Standing>> {
        let pose = world.pose(self.body)?;
        self.plates
            .iter()
            .map(|p| {
                let [a, b] = p.top.map(|e| pose.transform_point(e));
                let (long, down) = (b - a, pose.rotation * p.down);
                Some(Standing { corner: a, long, down, normal: long.cross(down).try_normalize()? })
            })
            .collect()
    }

    /// Its plates as the ground is to see them, for [`kn_terrain::Terrain::set_shores`] with every other shoring's.
    #[must_use]
    pub fn shores(&self, world: &World) -> Vec<Shore> {
        let plan = |p: DVec3| [Meters::new(p.x), Meters::new(p.z)];
        let shore = |s: &Standing| {
            let (a, b) = (s.corner, s.corner + s.long);
            let foot = det::min(a.y, b.y) + s.down.y;
            Shore { ends: [plan(a), plan(b)], foot: Meters::new(foot), top: Meters::new(det::min(a.y, b.y)) }
        };
        self.standing(world).unwrap_or_default().iter().map(shore).collect()
    }

    /// What the soil pressed on each plate over the last step, both its sides together, world, N.
    #[must_use]
    pub fn pressed(&self) -> &[DVec3] {
        &self.pressed
    }

    /// Presses the soil of `ground` on the body for the coming step, `loads` standing on it. Returns the largest
    /// pressure on a plate.
    pub fn press(&mut self, world: &mut World, ground: &Ground, loads: &[Bearing]) -> Pascals {
        let (Some(standing), Some(pose), Some((v, w))) =
            (self.standing(world), world.pose(self.body), world.velocity(self.body))
        else {
            return Pascals::new(0.0);
        };
        let soils = self.soils(&standing, ground, loads);
        let h = world.settings().step.value();
        // The springs' stiffness together, and what is left of the plates' travel for the step to follow them.
        let stiff: f64 = soils.iter().map(|b| steepest(b.states) / b.span * b.area).sum();
        let shrink = det::min(1.0, FOLLOWED * self.mass / det::max(stiff * h * h, 1e-9));
        let late = 0.75 * h + 0.2 * det::sqrt(self.mass / det::max(stiff * shrink, 1e-9));
        let mut most = 0.0_f64;
        let mut loads = vec![(DVec3::ZERO, DVec3::ZERO); standing.len()];
        for b in &soils {
            let arm = b.at - pose.position;
            let speed = (v + w.cross(arm)).dot(b.out);
            let drag = steepest(b.states) / b.span * shrink * late * speed;
            // Rubbing or not, the soil presses no less than its active pressure and no more than its passive.
            let [active, _, passive] = b.states;
            let p = det::clamp(between(b.states, b.into * shrink) + drag, active, passive);
            most = det::max(most, p);
            if let Some((force, moment)) = loads.get_mut(b.plate) {
                let push = b.out * (-p * b.area);
                *force += push;
                *moment += arm.cross(push);
            }
        }
        for (load, pressed) in loads.into_iter().zip(&mut self.pressed) {
            *pressed = load.0;
            push(world, self.body, pose.position, load);
        }
        Pascals::new(most)
    }
}

impl Shoring {
    /// The soil on both sides of every point of the plates `standing`.
    fn soils(&self, standing: &[Standing], ground: &Ground, loads: &[Bearing]) -> Vec<Beside> {
        let mut out = Vec::new();
        for ((plate, s), set) in standing.iter().enumerate().zip(&self.set) {
            let area = s.cell_area();
            for (at, stood) in s.points().zip(set) {
                for normal in [s.normal, -s.normal] {
                    if let Some((states, depth)) = soil(ground, (at, normal), loads) {
                        let span = det::max(depth, SHALLOW);
                        let into = (at - *stood).dot(normal) / span;
                        out.push(Beside { plate, at, out: normal, area, into, span, states });
                    }
                }
            }
        }
        out
    }
}

impl Standing {
    fn counts(&self) -> (u32, u32) {
        (steps(self.long.length(), ALONG), steps(self.down.length(), DEEP))
    }

    fn cell_area(&self) -> f64 {
        let (n, m) = self.counts();
        self.long.cross(self.down).length() / (f64::from(n) * f64::from(m))
    }

    /// The middles of its grid's cells.
    fn points(&self) -> impl Iterator<Item = DVec3> + '_ {
        let (n, m) = self.counts();
        let share = |i: u32, of: u32| (f64::from(i) + 0.5) / f64::from(of);
        (0..n).flat_map(move |i| (0..m).map(move |j| self.corner + self.long * share(i, n) + self.down * share(j, m)))
    }
}

/// The states of the soil on the side `out` of the plate at `at`, and how deep under its surface that is: none over the
/// ground there.
fn soil(ground: &Ground, (at, out): (DVec3, DVec3), loads: &[Bearing]) -> Option<([f64; 3], f64)> {
    // Read a cell and a half off the plate, clear of the cells it stands in.
    let beside = at + out * (1.5 * CELL.value());
    let cell = CellPos::under(Meters::new(beside.x), Meters::new(beside.z));
    let depth = ground.surface(cell) - at.y;
    if depth <= 0.0 {
        return None;
    }
    let height = i64::from(whole(libm::floor(at.y / UNIT.value())));
    let kind = ground.kind_at(cell, height).or_else(|| ground.kind_at(cell, ground.solid_units(cell)))?;
    let soil = Rankine::new(kind, ground.hold(cell, kind, [depth, depth].map(Meters::new)));
    let over = soil.unit_weight * depth + loads.iter().map(|l| spread(l, (at, out), depth)).sum::<f64>();
    Some((soil.states(over), depth))
}

/// What `load`, on the ground on the side `out` of a plate, adds to the pressure down `depth` under it at `at`, Pa.
fn spread(load: &Bearing, (at, out): (DVec3, DVec3), depth: f64) -> f64 {
    let middle = |c: i64| (f64::from(i32::try_from(c).unwrap_or(i32::MAX)) + 0.5) * CELL.value();
    let off = DVec3::new(middle(load.cell.x) - at.x, 0.0, middle(load.cell.z) - at.z);
    let broad = load.breadth.value() + depth;
    let within = off.dot(out) > 0.0 && off.x.abs() <= 0.5 * broad && off.z.abs() <= 0.5 * broad;
    if within { load.load.value() / (broad * broad) } else { 0.0 }
}

/// A whole number of units as an integer, held to what an `i32` holds: 86 km of height.
#[expect(clippy::as_conversions, clippy::cast_possible_truncation, reason = "clamped to an i32's range")]
fn whole(x: f64) -> i32 {
    det::clamp(x, f64::from(i32::MIN), f64::from(i32::MAX)) as i32
}

/// Puts `force` at the body's centre and `moment` as a couple (world axes).
fn push(world: &mut World, body: BodyId, centre: DVec3, (force, moment): (DVec3, DVec3)) {
    world.apply_force(body, force, centre);
    if let Some(axis) = moment.try_normalize() {
        let arm = axis.any_orthonormal_vector();
        let half = moment.cross(arm) * 0.5;
        world.apply_force(body, half, centre + arm);
        world.apply_force(body, -half, centre - arm);
    }
}

#[cfg(test)]
mod tests;
