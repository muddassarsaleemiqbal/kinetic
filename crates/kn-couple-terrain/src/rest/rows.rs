//! A rigid body resting on the ground's columns, through external rows (`terrain.md` §6.2 item 3).
//!
//! Each touch is a one-sided row along its normal through the body's point, closing its gap at most to zero
//! (`ExternalKind::Unilateral`), and two rows across it that hold the point still against the ground up to Coulomb's
//! limit `μ N` (`ExternalKind::Bounded` at no slip). The solver ties no row's cap to another's force, so the limit
//! is the normal force the same touch carried the step before (a touch new this step has none yet, for one step), and
//! it is shared between the two rows along the way friction acts, so the pair keeps within Coulomb's circle rather
//! than a square that reaches `√2 μ N` on its diagonal: against the touch's slip where it slides (Coulomb's law of
//! sliding friction), along the friction it last carried where it sticks, and `μ N / √2` each with neither. The rows are kept from step to step and moved onto each step's touches
//! (`World::set_external_row_sides`); a row with no touch this step is left with nothing to do.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, Shape, World};
use kn_terrain_world::World as Ground;

use super::reduce::reduce;
use super::touch::{Columns, Touch, box_touches, sphere_touches};

/// A touch's slip speed past which it slides, m/s: its friction then opposes its slip.
const SLIDING: f64 = 1e-4;

/// A rest row's gap when it has no touch: far past any step's motion.
const IDLE: f64 = 1e6;

/// The share of an overlap with the ground that is pushed out in a step. All of it at once threw a block that others lie on up off the corner it had
/// come down on, on to another, and a heap rocked so for good.
const EASES: f64 = 0.1;

/// A normal this near level is a wall's.
const LEVEL: f64 = 0.5;

/// A wall's depth to push into, m: as good as endless.
const FAR: f64 = 1e3;

/// What a touch carried the step before.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Carried {
    key: (u8, [i64; 3]),
    normal: f64,
    friction: DVec3,
}

/// A body resting on the ground's columns.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rest {
    body: BodyId,
    shape: Shape,
    friction: f64,
    /// Whether only the bank bears it, and loose soil parts round it.
    #[serde(default)]
    firm: bool,
    /// How the ground under it moves, m/s.
    #[serde(default)]
    moves: DVec3,
    /// Each touch's normal row and two friction rows.
    rows: Vec<[ExternalRowId; 3]>,
    /// The touches the rows hold this step, in the rows' order.
    held: Vec<Touch>,
    /// The friction rows' directions this step.
    across: Vec<[DVec3; 2]>,
}

impl Rest {
    /// `body`, of `shape` (a box or a sphere), resting on the ground with a friction coefficient `friction`. `None`
    /// for another shape (a capsule's or a cylinder's touches are not built yet) or a friction that is not finite and
    /// zero or more.
    #[must_use]
    pub fn new(body: BodyId, shape: Shape, friction: f64) -> Option<Self> {
        let known = matches!(shape, Shape::Box { .. } | Shape::Sphere { .. });
        (known && friction.is_finite() && friction >= 0.0).then_some(Self {
            body,
            shape,
            friction,
            firm: false,
            moves: DVec3::ZERO,
            rows: Vec::new(),
            held: Vec::new(),
            across: Vec::new(),
        })
    }

    /// From now on the ground under it moves along at `velocity`, m/s, as a slope's that slips ([`crate::Slump::moves`]) does: friction holds the body
    /// to that and not to a ground that stands.
    pub const fn ride(&mut self, velocity: DVec3) {
        self.moves = velocity;
    }

    /// It on the bank alone: loose soil parts round it and bears none of it, as it does a boulder's.
    #[must_use]
    pub(crate) fn through_loose(self) -> Self {
        Self { firm: true, ..self }
    }

    /// Sets the rows for the coming step from where the body stands on `ground`. False where the body is gone or a
    /// row could not be made or moved.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        self.prepare_against(world, ground, |_| None)
    }

    /// As [`Self::prepare`], against walls that give way: `wall` gives the force the ground on the side it pushes from
    /// along a level normal bears at the most, N, shared by the touches on that side, or `None` for one that never
    /// yields. A wall pushed into past that gives it and no more, and does not spring back.
    pub(crate) fn prepare_against(
        &mut self,
        world: &mut World,
        ground: &Ground,
        wall: impl Fn(DVec3) -> Option<f64>,
    ) -> bool {
        let carried = self.carried(world);
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return false };
        let h = world.settings().step.value();
        let reach = self.shape.local_half_extents().length();
        let margin = 0.005 + 2.0 * h * (v.length() + w.length() * reach);
        let columns = Columns { ground, firm: self.firm };
        let found = match self.shape {
            Shape::Box { half_extents } => box_touches(columns, half_extents, pose.position, pose.rotation, margin),
            Shape::Sphere { radius } => sphere_touches(columns, radius.value(), pose.position, margin),
            _ => Vec::new(),
        };
        let touches = reduce(&found);
        while self.rows.len() < touches.len() {
            let Some(rows) = self.new_rows(world, pose.position) else { return false };
            self.rows.push(rows);
        }
        self.held = touches;
        let sharing = |n: DVec3| self.held.iter().filter(|t| t.normal.dot(n) > 0.999_999).fold(0.0, |c, _| c + 1.0);
        let caps: Vec<Option<f64>> = self
            .held
            .iter()
            .map(|t| if t.normal.y.abs() < LEVEL { wall(t.normal).map(|f| f / sharing(t.normal)) } else { None })
            .collect();
        self.across.clear();
        let mut ok = true;
        for (i, rows) in self.rows.clone().iter().enumerate() {
            match self.held.get(i).copied() {
                Some(t) => {
                    let across = tangents(t.normal);
                    let before = carried.binary_search_by_key(&t.key, |c| c.key).ok().and_then(|k| carried.get(k));
                    let slip = v + w.cross(t.point - pose.position) - self.moves;
                    let kind = match caps.get(i).copied().flatten() {
                        Some(cap) => ExternalKind::Crush { gap: t.gap.max(0.0), cap, stroke: FAR },
                        None => ExternalKind::Unilateral { gap: t.gap.max(t.gap * EASES) },
                    };
                    ok &= self.hold(world, rows, (t, kind), across, before, slip - t.normal * slip.dot(t.normal));
                    self.across.push(across);
                }
                None => ok &= idle(world, rows),
            }
        }
        ok
    }

    /// The touches the rows hold this step.
    #[must_use]
    pub fn touches(&self) -> usize {
        self.held.len()
    }

    /// The ground's push on the body over the last step, along the touches' normals: the sum of the normal rows'
    /// forces, as a world vector.
    #[must_use]
    pub fn support(&self, world: &World) -> DVec3 {
        self.held
            .iter()
            .zip(&self.rows)
            .map(|(t, r)| t.normal * world.external_row_force(r[0]).unwrap_or(0.0))
            .fold(DVec3::ZERO, |a, b| a + b)
    }

    /// The friction on the body over the last step, as a world vector.
    #[must_use]
    pub fn friction(&self, world: &World) -> DVec3 {
        self.across
            .iter()
            .zip(&self.rows)
            .map(|(a, r)| {
                a[0] * world.external_row_force(r[1]).unwrap_or(0.0)
                    + a[1] * world.external_row_force(r[2]).unwrap_or(0.0)
            })
            .fold(DVec3::ZERO, |a, b| a + b)
    }

    /// What each touch held carried over the last step, by key.
    fn carried(&self, world: &World) -> Vec<Carried> {
        let mut out: Vec<Carried> = self
            .held
            .iter()
            .zip(&self.rows)
            .zip(&self.across)
            .map(|((t, r), a)| Carried {
                key: t.key,
                normal: world.external_row_force(r[0]).unwrap_or(0.0).max(0.0),
                friction: a[0] * world.external_row_force(r[1]).unwrap_or(0.0)
                    + a[1] * world.external_row_force(r[2]).unwrap_or(0.0),
            })
            .collect();
        out.sort_by_key(|c| c.key);
        out.dedup_by_key(|c| c.key);
        out
    }

    fn new_rows(&self, world: &mut World, at: DVec3) -> Option<[ExternalRowId; 3]> {
        let mut make = |dir: DVec3, kind: ExternalKind| {
            let side = [RowSide::Body { body: self.body, force: dir, point: at, moment: DVec3::ZERO }];
            world.add_external_row(&side, kind).ok()
        };
        let normal = make(DVec3::Y, ExternalKind::Unilateral { gap: IDLE })?;
        let a = make(DVec3::X, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?;
        let b = make(DVec3::Z, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?;
        Some([normal, a, b])
    }

    fn hold(
        &self,
        world: &mut World,
        rows: &[ExternalRowId; 3],
        (t, kind): (Touch, ExternalKind),
        across: [DVec3; 2],
        before: Option<&Carried>,
        slip: DVec3,
    ) -> bool {
        let side = |dir: DVec3| [RowSide::Body { body: self.body, force: dir, point: t.point, moment: DVec3::ZERO }];
        let limit = self.friction * before.map_or(0.0, |c| c.normal);
        // Sliding, friction opposes the slip (Coulomb); sticking, it lies where it last did.
        let f = if slip.length() > SLIDING { -slip } else { before.map_or(DVec3::ZERO, |c| c.friction) };
        let caps = if f.length() > 1e-9 * limit.max(1e-300) {
            [limit * f.dot(across[0]).abs() / f.length(), limit * f.dot(across[1]).abs() / f.length()]
        } else {
            [limit * core::f64::consts::FRAC_1_SQRT_2; 2]
        };
        let along = |cap: f64, way: DVec3| ExternalKind::Bounded { cap, slope: 0.0, rate: way.dot(self.moves) };
        let [n, a, b] = *rows;
        world.set_external_row_sides(n, &side(t.normal))
            && world.set_external_row(n, kind)
            && world.set_external_row_sides(a, &side(across[0]))
            && world.set_external_row(a, along(caps[0], across[0]))
            && world.set_external_row_sides(b, &side(across[1]))
            && world.set_external_row(b, along(caps[1], across[1]))
    }
}

/// Leaves a touch's rows with nothing to do.
fn idle(world: &mut World, rows: &[ExternalRowId; 3]) -> bool {
    let [n, a, b] = *rows;
    world.set_external_row(n, ExternalKind::Unilateral { gap: IDLE })
        && world.set_external_row(a, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })
        && world.set_external_row(b, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })
}

/// Two unit directions across `n`, fixed for a given `n`.
fn tangents(n: DVec3) -> [DVec3; 2] {
    let pick = if n.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
    let a = n.cross(pick).normalize_or_zero();
    [a, n.cross(a)]
}
