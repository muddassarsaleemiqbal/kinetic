//! What of the tools no body shows: the hoses, the leads, the flames and the powder.

use kn_couple_fire::Plume;
use kn_math::{DQuat, DVec3};
use kn_physics::{Pose, Shape, World};
use kn_units::{Meters, Watts};

use crate::rig::cylinder;

/// What a part is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ToolPart {
    /// A hose.
    Hose,
    /// A lead of the battery's plus.
    Red,
    /// A lead of its minus.
    Black,
    /// Flames.
    Flame,
    /// Powder in the air.
    Powder,
}

/// The pieces a hose or a lead is drawn in.
const PIECES: u32 = 10;

/// A hose or lead of `radius` m from `a` to `b`, hanging and lying `slack` m off the straight between them at its middle.
pub(super) fn slung(part: ToolPart, [a, b]: [DVec3; 2], slack: DVec3, radius: f64) -> Vec<(ToolPart, Shape, Pose)> {
    let at = |k: u32| {
        let t = f64::from(k) / f64::from(PIECES);
        a.lerp(b, t) + slack * (4.0 * t * (1.0 - t))
    };
    let piece = |k: u32| {
        let (from, to) = (at(k), at(k + 1));
        let way = to - from;
        let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
        (part, cylinder(radius, way.length() + radius), Pose::new(0.5 * (from + to), turn))
    };
    (0..PIECES).map(piece).collect()
}

/// The flames over a pan `wide` m across at `at` that gives `heat`, as three tongues that lean and rise and fall with `time`, s, about Heskestad's height.
pub(super) fn flames(at: DVec3, wide: f64, heat: Watts, time: f64) -> Vec<(ToolPart, Shape, Pose)> {
    let tall = Plume { heat, diameter: wide }.flame_height();
    if tall <= 0.0 {
        return Vec::new();
    }
    let tongue = |k: u32| {
        let part = f64::from(k);
        let turn = core::f64::consts::TAU * part / 3.0;
        let wave = kn_math::det::sin(core::f64::consts::TAU * (1.5 / kn_math::det::sqrt(wide)) * time + turn);
        let long = tall * (1.0 - 0.18 * part + 0.12 * wave);
        let foot = at + DVec3::new(kn_math::det::cos(turn), 0.0, kn_math::det::sin(turn)) * (0.18 * wide);
        let lean = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2 + 0.08 * wave);
        (ToolPart::Flame, cylinder(0.24 * wide, long), Pose::new(foot + lean * DVec3::X * (0.5 * long), lean))
    };
    (0..3).map(tongue).collect()
}

/// The jet of powder from `tip` along `along`, down to the level of `floor`, spreading as it goes.
pub(super) fn jet((tip, along): (DVec3, DVec3), floor: f64) -> Vec<(ToolPart, Shape, Pose)> {
    let far = if along.y < 0.0 { ((floor - tip.y) / along.y).min(6.0) } else { 6.0 };
    let turn = DQuat::from_rotation_arc(DVec3::X, along);
    let puff = |k: u32| {
        let t = (f64::from(k) + 0.5) / 6.0;
        (ToolPart::Powder, cylinder(0.02 + 0.16 * t, far / 6.0), Pose::new(tip + along * (far * t), turn))
    };
    (0..6).map(puff).collect()
}

/// Where `at` in the frame of `body` is.
pub(super) fn on(world: &World, body: kn_physics::BodyId, at: f64) -> Option<DVec3> {
    Some(world.pose(body)?.transform_point(DVec3::X * at))
}

/// A lead's thickness over its jacket, half of it, m.
pub(super) const LEAD: Meters = Meters::new(0.006);
