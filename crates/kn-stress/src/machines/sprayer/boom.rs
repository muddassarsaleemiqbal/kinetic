//! A half of the boom: pieces of truss end to end, each joined to the one before it by their bending stiffness, and a tip that breaks away.
//!
//! A truss bends as its chords stretch: `I = 2 A (d/2)²` for two pairs of chords of area `A` a pair, `d` apart. Between two pieces' middles the bend is lumped where they
//! meet, `1/k = l₁/(2 E I₁) + l₂/(2 E I₂)`, which gives a uniform cantilever cut in five its first frequency within a few per cent.

use kn_math::DVec3;
use kn_physics::{
    BodyId, Bushing, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Pose, RowSide, World,
};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter};

use crate::traction::crawler::{body, box_inertia};

/// Half the boom's length, m, and the nozzles' pitch.
pub(super) const REACH: f64 = 12.0;
const PITCH: f64 = 0.5;
const NOZZLES: u32 = 24;
/// How far the nozzles are under the truss's middle, m.
pub(super) const UNDER: f64 = 0.15;
/// The tip: its length, m, and mass, kg; what holds it, N·m, and how stiffly, N·m a rad, N·m·s; and how far its hinge leans, rad.
pub(super) const TIP: (f64, f64) = (1.0, 6.0);
const HOLDS: (f64, f64, f64) = (150.0, 2.0e4, 60.0);
/// A joint's stiffness along and across, N/m: two pins'.
const PINS: f64 = 4.0e7;
/// The share of critical a welded truss is damped by at the boom's first bending, whose rate is about this, rad/s.
const DAMPED: (f64, f64) = (0.02, 14.0);

/// A piece of truss.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Truss {
    /// Its length, m, and mass a metre, kg.
    pub(super) long: f64,
    pub(super) mass: f64,
    /// Its bending stiffness fore and aft, and up and down, N·m².
    pub(super) bends: [f64; 2],
    /// Its size fore and aft, and up and down, m.
    pub(super) size: [f64; 2],
}

/// The inner section: 40 × 40 × 3 mm chords 0.5 m apart and 0.8 m high; the outer: 30 × 30 × 2 mm ones 0.35 m apart and 0.5 m high. Steel, half their mass again
/// in lacing, pipe and nozzles.
pub(super) const INNER: Truss = Truss { long: 2.5, mass: 26.0, bends: [1.17e7, 4.0e7], size: [0.5, 0.8] };
pub(super) const OUTER: Truss = Truss { long: 2.4, mass: 14.0, bends: [2.9e6, 7.8e6], size: [0.35, 0.5] };

/// One half of it, from its root out.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Side {
    /// Each piece and half its length, m, the tip last, and which way it goes from the middle.
    pieces: Vec<(BodyId, f64)>,
    way: f64,
    /// How far out the root is, m, and the joint there.
    root: (f64, JointId),
    /// The tip's hinge and what holds it.
    tip: Option<(JointId, ExternalRowId)>,
}

/// The bend between a piece `a` and the next, `b`, N·m a rad, fore and aft and up and down.
fn between(a: Truss, b: Truss) -> [f64; 2] {
    let one = |k: fn(&Truss) -> f64| 1.0 / (0.5 * a.long / k(&a) + 0.5 * b.long / k(&b));
    [one(|t| t.bends[0]), one(|t| t.bends[1])]
}

impl Side {
    /// Hangs `trusses` one after another on `from`, a piece like the first one whose end is `out` from its middle, `way` along z, and a tip on the last if `tipped`.
    pub(super) fn new(
        world: &mut World,
        (from, out, way): (BodyId, f64, f64),
        trusses: &[Truss],
        (tipped, group): (bool, u32),
    ) -> Option<Self> {
        let start = world.pose(from)?;
        let (mut last, mut end, mut like) = (from, out, *trusses.first()?);
        like.long = 2.0 * out;
        let mut at = out;
        let mut pieces = Vec::with_capacity(trusses.len() + 1);
        let mut root = None;
        for &t in trusses {
            let half = 0.5 * t.long;
            let pose = Pose::new(start.transform_point(DVec3::Z * (way * (at + half))), start.rotation);
            let size = DVec3::new(t.size[0], t.size[1], t.long);
            let mass = t.mass * t.long;
            let piece = body(world, (mass, size), box_inertia(mass, size), pose, group)?;
            let [yaw, lift] = between(like, t);
            let spring = |k: f64| (NewtonMetersPerRadian::new(k), damps(k));
            // The joint's frame has its x along the boom, its y up and its z back: it twists, bends fore and aft, and bends up and down.
            let (twist, yaw, lift) = (spring(lift), spring(yaw), spring(lift));
            let bushing = Bushing {
                linear: [NewtonsPerMeter::new(PINS); 3],
                linear_damping: [NewtonSecondsPerMeter::new(2.0 * 0.1 * libm::sqrt(PINS * mass)); 3],
                angular: [twist.0, yaw.0, lift.0],
                angular_damping: [twist.1, yaw.1, lift.1],
                ..Bushing::default()
            };
            let (a, b) = (DVec3::Z * (way * end), DVec3::Z * (-way * half));
            let joint =
                world.add_joint(last, piece, &JointDesc::new(JointKind::Bushing(bushing), a, b, DVec3::Z)).ok()?;
            root = root.or(Some((out, joint)));
            pieces.push((piece, half));
            (last, end, like) = (piece, half, t);
            at += t.long;
        }
        let mut side = Self { pieces, way, root: root?, tip: None };
        if tipped {
            let (long, mass) = TIP;
            let half = 0.5 * long;
            let pose = Pose::new(start.transform_point(DVec3::Z * (way * (at + half))), start.rotation);
            let size = DVec3::new(0.08, 0.08, long);
            let tip = body(world, (mass, size), box_inertia(mass, size), pose, group)?;
            let (a, b) = (DVec3::Z * (way * end), DVec3::Z * (-way * half));
            let hinge =
                world.add_joint(last, tip, &JointDesc::new(JointKind::Hinge { limits: None }, a, b, DVec3::Y)).ok()?;
            let free = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
            let row = world.add_external_row(&[RowSide::Joint { joint: hinge, j: DVec3::X }], free).ok()?;
            side.pieces.push((tip, half));
            side.tip = Some((hinge, row));
        }
        Some(side)
    }

    /// Sets the spring that holds the tip out: stiff up to what its cam gives, and that all the way back.
    pub(super) fn latch(&self, world: &mut World) {
        let Some((_, row)) = self.tip else { return };
        let (most, stiffness, damping) = HOLDS;
        let kind = ExternalKind::Compliant { stiffness, damping, position: self.turned(world), least: -most, most };
        world.set_external_row(row, kind);
    }

    fn turned(&self, world: &World) -> f64 {
        match self.tip.and_then(|(j, _)| world.joint_motion(j)) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        }
    }

    /// How far the tip is swung back, rad.
    pub(super) fn swung(&self, world: &World) -> f64 {
        self.way * self.turned(world)
    }

    /// The bending at its root, N·m.
    pub(super) fn root(&self, world: &World) -> f64 {
        world.joint_load(self.root.1).map_or(0.0, |l| l.bending().value())
    }

    /// Its nozzles, world, from the middle out.
    pub(super) fn nozzles(&self, world: &World) -> impl Iterator<Item = DVec3> {
        (0..NOZZLES).filter_map(move |k| self.point(world, (f64::from(k) + 0.5) * PITCH, -UNDER))
    }

    /// The point `out` from the middle along it and `up` of its line, world; on the middle piece as if that were the root's, straight on.
    pub(super) fn point(&self, world: &World, out: f64, up: f64) -> Option<DVec3> {
        let mut from = self.root.0;
        let last = self.pieces.len().checked_sub(1)?;
        for (k, &(piece, half)) in self.pieces.iter().enumerate() {
            if out <= from + 2.0 * half || k == last {
                let local = DVec3::new(0.0, up, self.way * (out - from - half));
                return Some(world.pose(piece)?.transform_point(local));
            }
            from += 2.0 * half;
        }
        None
    }

    /// Its pieces, the tip last.
    #[cfg(test)]
    pub(super) fn pieces(&self) -> impl Iterator<Item = BodyId> {
        self.pieces.iter().map(|p| p.0)
    }
}

/// The damping of a bend of stiffness `k`, in proportion to it: `c = 2 ζ k / ω`.
fn damps(k: f64) -> NewtonMeterSecondsPerRadian {
    NewtonMeterSecondsPerRadian::new(2.0 * DAMPED.0 * k / DAMPED.1)
}
