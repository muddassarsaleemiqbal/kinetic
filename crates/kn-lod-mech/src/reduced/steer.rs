//! A reduced vehicle's wheels, stood on their slides as its linkage has them.
//!
//! Steered, its rack or its steering arm goes on as its own drive has it, and its wheels stand where
//! the linkage's geometry then puts them, the travel left to their slides. What the road does to the wheels comes back
//! to the rack by virtual work: the load at each wheel's hinge along the way the carrier goes with the rack (Gillespie,
//! *Fundamentals of Vehicle Dynamics*, SAE 1992, chapter 8: the steering moments), so that a rack held on a spring
//! gives as it does under the whole linkage.
//!
//! A slide's own tables ([`Path`](super::Path)) stay those of the wheel as the tree was made: at full lock its camber goes
//! otherwise with its travel.

use kn_math::{DQuat, DVec3, rotation_vector};
use kn_physics::{ExternalKind, JointId, JointMotion, Pose, RowSide, World};

use super::{Group, ReduceError, ReducedTree, Steer};
use crate::linkage::{Hub, Linkage};

/// The farthest a held joint is taken at once, m or rad, so that Newton's method starts near its answer.
const STRIDE: f64 = 0.02;
/// How far it is moved to read how its wheels go with it, m or rad.
const NUDGE: f64 = 1e-4;
/// The least its load changes by, N or N·m: less than this wakes nothing.
const FELT: f64 = 1.0;
/// How far a travel turns a wheel's carrier, rad, before it is stood so on its slide: a ninth of a degree.
const LEANS: f64 = 2e-3;
/// The most that load is, N or N·m: past any vehicle's.
const MOST: f64 = 1e9;

/// A row that pushes with `force` alone, wherever its joint goes: a spring of 1 N/m pressed that far.
fn pushing(force: f64) -> ExternalKind {
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: -force, least: -MOST, most: MOST }
}

/// How far along or round a held joint is now, m or rad.
fn stands(world: &World, joint: JointId) -> Option<f64> {
    match world.joint_motion(joint)? {
        JointMotion::Sliding { travel, .. } => Some(travel.value()),
        JointMotion::Turning { angle, .. } => Some(angle.value()),
    }
}

impl Steer {
    /// Moves the ends it carries, its joint `by` past where the linkage was read.
    fn carry(&self, linkage: &mut Linkage, by: f64) {
        for &(pin, parent) in &self.pins {
            let Some(p) = linkage.pins.get_mut(pin) else { continue };
            let (anchor, frame) = if parent {
                (&mut p.desc.anchor_parent, &mut p.desc.frame_parent)
            } else {
                (&mut p.desc.anchor_child, &mut p.desc.frame_child)
            };
            if let Some(about) = self.about {
                let turn = DQuat::from_axis_angle(self.axis, by);
                *anchor = about + turn * (*anchor - about);
                *frame = (turn * *frame).normalize();
            } else {
                *anchor += self.axis * by;
            }
        }
    }
}

impl Group {
    /// Its linkage with what steers it where it is set.
    pub(super) fn steered(&self) -> Linkage {
        let mut out = self.linkage.clone();
        for s in &self.steers {
            s.carry(&mut out, s.set - s.read);
        }
        out
    }

    /// Takes what steers it to `to`, its parts from where they stand at `poses` to where that puts them, its hubs'
    /// travels as they are; `None`, and nothing changes, where the linkage does not reach.
    fn steer(&mut self, to: &[f64], poses: &[Pose]) -> Option<Vec<Pose>> {
        let from: Vec<f64> = self.steers.iter().map(|s| s.set).collect();
        let far = from.iter().zip(to).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        let strides = kn_math::det::max((far / STRIDE).ceil(), 1.0);
        let travels = self.linkage.travels(poses);
        let (mut out, mut done) = (Some(poses.to_vec()), 0.0);
        while done < strides && out.is_some() {
            done += 1.0;
            for ((s, a), b) in self.steers.iter_mut().zip(&from).zip(to) {
                s.set = a + (b - a) * (done / strides);
            }
            out = out.and_then(|poses| self.steered().at(&poses, &travels));
        }
        if out.is_none() {
            for (s, a) in self.steers.iter_mut().zip(from) {
                s.set = a;
            }
        }
        out
    }

    /// Reads how its hubs go with each thing that steers it, its parts at `poses`.
    fn read_arms(&mut self, poses: &[Pose]) {
        let travels = self.linkage.travels(poses);
        for k in 0..self.steers.len() {
            let mut moved = self.steered();
            let Some(steer) = self.steers.get(k) else { continue };
            steer.carry(&mut moved, NUDGE);
            let Some(ends) = moved.at(poses, &travels) else { continue };
            let arm = |h: &Hub| {
                let (Some(a), Some(b)) = (poses.get(h.part), ends.get(h.part)) else {
                    return (DVec3::ZERO, DVec3::ZERO);
                };
                let turn = rotation_vector(b.rotation * a.rotation.inverse());
                (turn / NUDGE, (b.transform_point(h.point) - a.transform_point(h.point)) / NUDGE)
            };
            let arms = self.linkage.hubs.iter().map(arm).collect();
            if let Some(steer) = self.steers.get_mut(k) {
                steer.arms = arms;
            }
        }
    }
}

impl ReducedTree {
    /// Gives what steers it its wheels' load from here on ([`ReducedTree::push_steering`]).
    pub(super) fn feel(&mut self, world: &mut World) -> Result<(), ReduceError> {
        let Some(out) = &self.out else { return Err(ReduceError::Not) };
        for (g, stood) in self.groups.iter_mut().zip(&out.stood) {
            g.read_arms(stood);
            for s in &mut g.steers {
                let side = RowSide::Joint { joint: s.joint, j: DVec3::X };
                let row = world.add_external_row(&[side], pushing(0.0)).map_err(ReduceError::Spring)?;
                s.felt = Some((row, 0.0));
            }
        }
        Ok(())
    }

    /// Pushes what steers it with its wheels' loads over the last step.
    pub(super) fn push_steering(&mut self, world: &mut World) {
        let Some(frame) = world.pose(self.frame) else { return };
        for g in &mut self.groups {
            for s in &mut g.steers {
                let mut push = 0.0;
                for (strut, (turn, way)) in g.struts.iter().filter_map(|&i| self.struts.get(i)).zip(&s.arms) {
                    let [load, moment] = strut.load(world, &frame);
                    push += load.dot(*way) + moment.dot(*turn);
                }
                if let Some((row, was)) = &mut s.felt
                    && (push - *was).abs() > FELT
                {
                    *was = push;
                    world.set_external_row(*row, pushing(push));
                }
            }
        }
    }

    /// Reads what steers it where it stands, the vehicle whole.
    pub(super) fn read_steering(&mut self, world: &World) {
        for s in self.groups.iter_mut().flat_map(|g| &mut g.steers) {
            s.set = stands(world, s.joint).unwrap_or(s.set);
        }
    }

    /// Stands its wheels' carriers on their slides as what steers them has them, where that has gone `least` or more,
    /// and as their linkages have them at their travels, where that has turned one by [`LEANS`]. The turn that gave each it
    /// moved, by its wheel's hinge, a rotation vector in the world: the wheel is there at once, at no rate.
    pub(super) fn follow(&mut self, world: &mut World, least: f64) -> Vec<(JointId, DVec3)> {
        let mut turned_by = Vec::new();
        let Some(out) = &mut self.out else { return turned_by };
        for (g, stood) in self.groups.iter_mut().zip(&mut out.stood) {
            let to: Vec<f64> = g.steers.iter().map(|s| stands(world, s.joint).unwrap_or(s.set)).collect();
            let turned = g.steers.iter().zip(&to).any(|(s, x)| (s.set - x).abs() > least);
            // Where it does not reach it stays as it was, as a rod at its rack's stop does.
            let steered = if turned { g.steer(&to, stood) } else { None };
            if let Some(poses) = &steered {
                g.read_arms(poses);
                stood.clone_from(poses);
            }
            for ((hub, stood_at), &i) in g.linkage.hubs.iter().zip(g.linkage.travels(stood)).zip(&g.struts) {
                let (Some(strut), Some(&slide)) = (self.struts.get(i), out.slides.get(i)) else { continue };
                let (Some(carrier), Some(leant)) = (stood.get(hub.part), out.leant.get_mut(i)) else { continue };
                let (now, was) = (strut.path.at(strut.travel(world, slide).0), strut.path.at(stood_at));
                let lean = now.lean - was.lean;
                if steered.is_none() && (lean - *leant).length() < LEANS {
                    continue;
                }
                *leant = lean;
                let point = carrier.transform_point(hub.point) + now.aside - was.aside;
                let rotation = (DQuat::from_scaled_axis(lean) * carrier.rotation).normalize();
                let desc = strut.slide(&Pose::new(point - rotation * hub.point, rotation));
                let on_frame = Pose::new(desc.anchor_parent, desc.frame_parent);
                let from = world.pose(strut.carrier);
                world.hold_at(slide, on_frame, Pose::new(desc.anchor_child, desc.frame_child));
                if let Some((from, to)) = from.zip(world.pose(strut.carrier)) {
                    turned_by.push((strut.hub, rotation_vector(to.rotation * from.rotation.inverse())));
                }
            }
        }
        turned_by
    }
}
