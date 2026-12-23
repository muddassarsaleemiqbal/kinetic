//! A buffer stop at the end of a track (`rail.md` §6.1; `catalogue/world.md`): a vehicle's two buffers against its face.
//!
//! A stop built into the ground stands fast. One clamped to the rails is pushed along them once the buffers press it
//! harder than its shoes hold, at that force, and stays where the train has left it; at the end of its run it stands
//! fast too. So a train's energy goes first into its own buffers and then into the shoes, and none of it comes back from
//! those.

use kn_math::DVec3;
use kn_physics::{ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_rail::coupler::Draft;
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::gear::{Gear, IDLE, Set, Ways};
use super::link::Hitch;

/// How near its shoes' grip the push must come for the stop to have slid, a share of it: the solve's own tolerance.
const SLIDES: f64 = 1e-6;

/// A buffer stop and the vehicle that may run into it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BufferStop {
    /// The vehicle's buffer heads, their springs and their rows.
    heads: [Hitch; 2],
    gears: [Gear; 2],
    rows: [ExternalRowId; 2],
    /// A buffer's spring and the steel in series with it.
    spring: Draft,
    plunger: f64,
    /// A point of its face as it was built, and the level way the track runs out through it.
    face: DVec3,
    out: DVec3,
    /// What its shoes hold with, N, how far they may slide and how far they have, m.
    grip: f64,
    run: f64,
    slid: f64,
}

impl BufferStop {
    /// A stop whose face stands at `face`, square to `out`, the way the track runs out through it, before a vehicle whose
    /// two buffer heads are `heads`, each a spring `spring` in series with a plunger; its shoes hold the rails with `grip`
    /// over a `run`, none for a stop built into the ground. Its rows are added to `world`.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row, or a way that is no direction, a plunger that is not stiff or a grip or run below
    /// nothing.
    pub fn new(
        world: &mut World,
        heads: [Hitch; 2],
        (spring, plunger): (Draft, NewtonsPerMeter),
        (face, out): (DVec3, DVec3),
        (grip, run): (Newtons, Meters),
    ) -> Result<Self, JointError> {
        let out = out.try_normalize().ok_or(JointError::BadExternalRow)?;
        let (k, grip, run) = (plunger.value(), grip.value(), run.value());
        let fine = k.is_finite() && k > 0.0 && grip >= 0.0 && run >= 0.0 && face.is_finite();
        if !fine {
            return Err(JointError::BadExternalRow);
        }
        let mut row = |hitch: Hitch| {
            let point = world.pose(hitch.body).ok_or(JointError::NoSuchBody)?.transform_point(hitch.point);
            world.add_external_row(&[side(hitch, point, out)], IDLE.kind)
        };
        let [left, right] = heads;
        let rows = [row(left)?, row(right)?];
        let gears = [Gear::new(spring, 0.0, k, Ways::Buff); 2];
        Ok(Self { heads, gears, rows, spring, plunger: k, face, out, grip, run, slid: 0.0 })
    }

    /// Where head `hitch` stands off the face, positive clear of it, the rate that grows at, and its point.
    fn stands(&self, world: &World, hitch: Hitch) -> Option<(f64, f64, DVec3)> {
        let (pose, (v, w)) = (world.pose(hitch.body)?, world.velocity(hitch.body)?);
        let point = pose.transform_point(hitch.point);
        let clear = (self.face - point).dot(self.out) + self.slid;
        Some((clear, -(v + w.cross(point - pose.position)).dot(self.out), point))
    }

    /// The most each buffer can press it with: half its shoes' grip, or all it is given once it stands fast.
    fn most(&self) -> f64 {
        if self.slid < self.run { 0.5 * self.grip } else { f64::INFINITY }
    }

    /// Sets its rows for the coming step. False where the vehicle is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let h = world.settings().step.value();
        let bears = self.most();
        let mut set = true;
        for k in 0..2 {
            let (Some(hitch), Some(row)) = (self.heads.get(k).copied(), self.rows.get(k).copied()) else {
                return false;
            };
            let Some((clear, rate, point)) = self.stands(world, hitch) else { return false };
            let Some(gear) = self.gears.get_mut(k) else { return false };
            let Set { kind, sprung } = gear.kind(clear, rate, h);
            let kind = match kind {
                ExternalKind::Compliant { stiffness, damping, position, least, most } => ExternalKind::Compliant {
                    stiffness,
                    damping,
                    position,
                    least: least.min(bears),
                    most: most.min(bears),
                },
                other => other,
            };
            set &= world.set_external_row_sides(row, &[side(hitch, point, self.out)])
                && world.set_external_row(row, kind)
                && world.average_external_row(row, sprung);
        }
        set
    }

    /// After the step: each buffer's closure and branch, and how far the stop has been pushed along.
    pub fn finish(&mut self, world: &World) {
        let bears = self.most();
        let forces = self.rows.map(|row| world.compliant_row_force_now(row).unwrap_or(0.0));
        // Where a buffer pressed with all the shoes hold, its spring stands closed by that much and the stop has made way
        // for the rest.
        let closed = self.closed_at(bears);
        for (hitch, force) in self.heads.into_iter().zip(forces) {
            if bears.is_finite()
                && force >= bears * (1.0 - SLIDES)
                && let Some((clear, ..)) = self.stands(world, hitch)
            {
                self.slid += (-closed - clear).max(0.0);
            }
        }
        for (k, force) in forces.into_iter().enumerate() {
            let stands = self.heads.get(k).and_then(|h| self.stands(world, *h));
            if let (Some((clear, rate, _)), Some(gear)) = (stands, self.gears.get_mut(k)) {
                gear.read(force, clear, rate);
            }
        }
    }

    /// How far a buffer and its plunger close, together, under `force` on the spring's loading line.
    fn closed_at(&self, force: f64) -> f64 {
        let (from, solid, stroke) =
            (self.spring.preload.value(), self.spring.solid.value(), self.spring.stroke.value());
        let share = if solid > from { ((force - from) / (solid - from)).clamp(0.0, 1.0) } else { 1.0 };
        share * stroke + force / self.plunger
    }

    /// Each buffer's push over the last step.
    #[must_use]
    pub fn pushes(&self) -> [Newtons; 2] {
        self.gears.map(|g| Newtons::new(g.force()))
    }

    /// How far each buffer is pressed in.
    #[must_use]
    pub fn closures(&self) -> [Meters; 2] {
        self.gears.map(|g| Meters::new(g.closure()))
    }

    /// How far it has been pushed along its rails.
    #[must_use]
    pub const fn slid(&self) -> Meters {
        Meters::new(self.slid)
    }
}

/// The row's side on the vehicle at a buffer head's `point`: the stop pushes it back along the track.
fn side(hitch: Hitch, point: DVec3, out: DVec3) -> RowSide {
    RowSide::Body { body: hitch.body, force: -out, point, moment: DVec3::ZERO }
}
