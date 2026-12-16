//! A body's loads on the step an impact comes, read as the impact's energy-equivalent static load rather than its
//! impulse over the step (`docs/design/damage-wear-structure.md` §7.2 (1), #59; decisions §105).
//!
//! A contact's impulse over the step grows as `1/h` for a stiff impact, so a weld checked on it broke or held by the
//! step length. On a step where a contact closes at more than [`CLOSING`], its pair's push is replaced by
//! `F = m v √(k_s / (m + m_s))` along its normal ([`Impact::load`]): `v` the closing speed at the step's start, `m` the
//! other body's mass at the point, `k_s` and `m_s` the frame's local stiffness and modal mass there, held at the body's
//! other supports (its joints, along each axis, and its other contacts, along their normals, let go where they would
//! pull). Those supports take its static reactions in place of their own impulses,
//! which the impact's spike is in too. The body's weight
//! and its supports' steady loads are left out for that step: against an impact's they are small, and they come back
//! the next.
//!
//! Where no load can be read so (the other body fixed, a body struck free of supports that could hold the blow), the
//! impulse stands.

use std::collections::BTreeMap;

use kn_math::DVec3;
use kn_physics::{BodyId, BodyLoad, Pose, World};
use kn_structure::{Frame, PointLoad, Scratch};

use super::groups::local_loads;

/// The closing speed (m/s) above which a contact is an impact: well above a resting contact's, the speed gravity gives
/// in a step (0.04 m/s at 240 Hz).
pub(super) const CLOSING: f64 = 0.1;

/// One contact point's push on a body, world frame, from either solver (`kn_physics::Touch`, `kn_implicit::Touch`).
#[derive(Clone, Copy, Debug)]
pub(super) struct Touch<K> {
    /// Where it acts.
    pub(super) at: DVec3,
    /// Its normal, unit, into the body.
    pub(super) normal: DVec3,
    /// Its force on the body (N).
    pub(super) force: DVec3,
    /// What it touches.
    pub(super) other: K,
    /// The other side's mass at the point along the normal (kg); infinite if fixed.
    pub(super) other_mass: f64,
    /// How fast the other side closed on the body at the point along the normal as the step began (m/s).
    pub(super) closing: f64,
}

/// Each body's centre and its linear and angular velocity at the start of a step, read before it.
pub(super) type Before = BTreeMap<BodyId, (DVec3, DVec3, DVec3)>;

/// The centre and velocity of each of `bodies` before the world steps.
pub(super) fn before(world: &World, bodies: impl Iterator<Item = BodyId>) -> Before {
    bodies
        .filter_map(|b| {
            let (pose, (v, w)) = (world.pose(b)?, world.velocity(b)?);
            Some((b, (pose.position, v, w)))
        })
        .collect()
}

/// `body`'s contact points this step ([`World::touches`]), each with the speed it closed at, from the velocities
/// `before` the step (a body not in it taken as still).
pub(super) fn world_touches(
    world: &World,
    before: &Before,
    body: BodyId,
    read: &mut Vec<kn_physics::Touch>,
) -> Vec<Touch<BodyId>> {
    world.touches(body, read);
    let at = |b: BodyId, p: DVec3| before.get(&b).map_or(DVec3::ZERO, |(c, v, w)| *v + w.cross(p - *c));
    read.iter()
        .map(|t| Touch {
            at: t.at,
            normal: t.normal,
            force: t.force,
            other: t.other,
            other_mass: t.other_mass,
            closing: (at(t.other, t.at) - at(body, t.at)).dot(t.normal),
        })
        .collect()
}

/// `body`'s contact points in `solver`'s last tick ([`kn_implicit::Solver::indexed_touches`]).
pub(super) fn implicit_touches(
    solver: &kn_implicit::Solver,
    index: &kn_implicit::ReactionIndex,
    body: usize,
    read: &mut Vec<kn_implicit::Touch>,
) -> Vec<Touch<Option<usize>>> {
    solver.indexed_touches(index, body, read);
    read.iter()
        .map(|t| Touch {
            at: t.at,
            normal: t.normal,
            force: t.force,
            other: t.other,
            other_mass: t.other_mass,
            closing: t.closing,
        })
        .collect()
}

/// The loads on a body at `pose` in its frame's coordinates, its impact's read by its energy-equivalent load; `None`
/// when no contact of its is an impact the rule can read (see the module documentation). `joints` are where its joints
/// act on it, `touches` its contact points.
pub(super) fn impact_loads<K: Copy + PartialEq>(
    frame: &Frame,
    pose: Pose,
    (joints, touches): (&[DVec3], &[Touch<K>]),
    scratch: &mut Scratch,
) -> Option<Vec<PointLoad>> {
    // The struck pair: of those closing past the threshold, the one pushing hardest.
    let struck = touches
        .iter()
        .filter(|t| t.closing > CLOSING && t.other_mass.is_finite())
        .max_by(|a, b| a.force.length().total_cmp(&b.force.length()))?
        .other;
    let pair: Vec<&Touch<K>> = touches.iter().filter(|t| t.other == struck).collect();
    let push: f64 = pair.iter().map(|t| t.force.dot(t.normal).max(0.0)).sum();
    if push <= 0.0 {
        return None;
    }
    // The pair's centre of push, its mean normal, its fastest closing and its lightest mass.
    let at = pair.iter().map(|t| t.at * t.force.dot(t.normal).max(0.0)).sum::<DVec3>() / push;
    let normal = pair.iter().map(|t| t.normal * t.force.dot(t.normal).max(0.0)).sum::<DVec3>().normalize_or_zero();
    let v = pair.iter().map(|t| t.closing).fold(0.0, f64::max);
    let mass = pair.iter().map(|t| t.other_mass).fold(f64::INFINITY, f64::min);
    let turn = pose.rotation.inverse();
    let local = |p: DVec3| turn * (p - pose.position);
    // Each support's point and the directions it holds along: a joint along each axis, a contact along its normal.
    // Contacts only push: one whose reaction pulls is let go, the most pulling first, and the rest solved again (an
    // active set, as a unilateral contact is solved).
    let held: Vec<(DVec3, Vec<DVec3>)> =
        joints.iter().map(|&p| (local(p), vec![DVec3::X, DVec3::Y, DVec3::Z])).collect();
    let mut pushing: Vec<(DVec3, DVec3)> =
        touches.iter().filter(|t| t.other != struck).map(|t| (local(t.at), turn * t.normal)).collect();
    let (at, normal) = (local(at), turn * normal);
    let mut supports: Vec<(DVec3, DVec3)> = Vec::new();
    let impact = loop {
        supports.clear();
        for (p, dirs) in &held {
            supports.extend(dirs.iter().map(|d| (*p, *d)));
        }
        supports.extend(&pushing);
        let impact = frame.impact(at, normal, &supports, scratch)?;
        let pulls = impact.reactions.iter().skip(3 * held.len()).copied().enumerate();
        let worst = pulls.min_by(|a, b| a.1.total_cmp(&b.1));
        match worst {
            Some((i, r)) if r < -1e-9 => {
                pushing.remove(i);
            }
            _ => break impact,
        }
    };
    let force = impact.load(mass, v);
    let mut out = vec![PointLoad { at, force: normal * force, moment: DVec3::ZERO }];
    out.extend(supports.iter().zip(&impact.reactions).filter(|(_, r)| **r != 0.0).map(|(&(p, d), r)| PointLoad {
        at: p,
        force: d * (r * force),
        moment: DVec3::ZERO,
    }));
    Some(out)
}

/// A body's loads for a weld check, in its frame's coordinates: `read` as the world gives them (its joints' first,
/// then a load for each of `touches`), its impact's by the energy-equivalent rule where it has one ([`impact_loads`]),
/// and `extra` (a pull on it) besides; and whether it took an impact's.
pub(super) fn check_loads<K: Copy + PartialEq>(
    frame: &Frame,
    pose: Pose,
    (read, touches): (&[BodyLoad], &[Touch<K>]),
    extra: Option<BodyLoad>,
    scratch: &mut Scratch,
) -> (Vec<PointLoad>, bool) {
    let joints: Vec<DVec3> = read.iter().take(read.len().saturating_sub(touches.len())).map(|l| l.at).collect();
    let (mut loads, impact) = match impact_loads(frame, pose, (&joints, touches), scratch) {
        Some(loads) => (loads, true),
        None => (local_loads(pose, read), false),
    };
    if let Some(l) = extra {
        loads.extend(local_loads(pose, &[l]));
    }
    (loads, impact)
}
