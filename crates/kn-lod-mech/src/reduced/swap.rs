//! The exchange itself, and the reduced tree's forces while it stands in for its vehicle.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    ExternalKind, JointDesc, JointId, JointKind, JointMotion, Payload, Placed, Pose, RowSide, StandIn, World,
};
use kn_units::{Joules, Kilograms, Meters};

use super::{Out, ReduceError, ReducedTree, Strut};
use crate::linkage::{Linkage, Twist};

/// The least a slide's force changes by, as a share of its spring's over a centimetre: less than this wakes nothing.
const FELT: f64 = 1e-3;
/// The softest a slide's spring is set, as a share of where the vehicle stood: a linkage that softens with travel is
/// still held by a spring.
const SOFTEST: f64 = 0.01;
/// The most a slide's spring gives, N: past any vehicle's.
const MOST: f64 = 1e9;
/// How far a held joint goes, m or rad, before the wheels it steers follow: under a twentieth of a degree of theirs.
const FOLLOWS: f64 = 1e-4;

impl ReducedTree {
    /// Puts the reduced tree in the vehicle's place: its linkages' parts out of the world, a slide on each wheel.
    /// Returns the kinetic energy the parts had in motions of their own, which it cannot carry. The vehicle's momentum
    /// stays.
    ///
    /// # Errors
    ///
    /// [`ReduceError::Not`] where it is reduced already, [`ReduceError::Swap`] where a part is in use (a rope, an
    /// external row) or a joint has broken since; the world is unchanged.
    pub fn reduce(&mut self, world: &mut World) -> Result<Joules, ReduceError> {
        let frame = world.pose(self.frame).filter(|_| self.out.is_none()).ok_or(ReduceError::Not)?;
        self.read_steering(world);
        let mut stood = Vec::new();
        for g in &self.groups {
            let poses: Option<Vec<Pose>> =
                g.bodies.iter().map(|&b| world.pose(b).map(|p| frame.inverse().compose(&p))).collect();
            stood.push(poses.ok_or(ReduceError::Not)?);
        }
        let mut stands = Vec::new();
        for s in &self.struts {
            let carrier = world.pose(s.carrier).ok_or(ReduceError::Not)?;
            stands.push(StandIn {
                parent: self.frame,
                child: s.carrier,
                desc: s.slide(&frame.inverse().compose(&carrier)),
            });
        }
        let mut loads: Vec<_> =
            self.struts.iter().map(|s| (s.carrier, Payload::point(Kilograms::new(s.load), s.load_at()))).collect();
        loads.push((self.frame, self.frame_load(&stood)));
        let (swapped, slides) = world.swap_out(&self.spared(), &loads, &stands).map_err(ReduceError::Swap)?;
        let (lost, leant) = (swapped.energy(), vec![DVec3::ZERO; slides.len()]);
        self.out = Some(Out { swapped, slides, springs: Vec::new(), stood, leant });
        self.springs(world)?;
        self.feel(world)?;
        self.drive(world);
        Ok(lost)
    }

    /// Puts a spring on each slide.
    fn springs(&mut self, world: &mut World) -> Result<(), ReduceError> {
        let Some(out) = &mut self.out else { return Err(ReduceError::Not) };
        for (s, &slide) in self.struts.iter().zip(&out.slides) {
            let side = RowSide::Joint { joint: slide, j: DVec3::X };
            let row = world.add_external_row(&[side], s.spring(s.stiffness, 0.0)).map_err(ReduceError::Spring)?;
            // It swings as slowly as the vehicle rides, which the steps resolve: it takes no energy of its own.
            world.average_external_row(row, true);
            out.springs.push((row, s.stiffness));
        }
        Ok(())
    }

    /// Sets its slides' springs for the coming step, to the linkages' own force and stiffness where the wheels' travels
    /// have them: call it before each step while the vehicle is reduced. How far its steering and its travels turned each
    /// wheel's carrier, by the wheel's hinge, as rotation vectors in the world: at once and at no rate, so whatever goes
    /// by how fast a wheel is steered, as its tyre's tread does, is to be told.
    ///
    /// They are rows of the solver's and not the slides' own compliance, so that they are solved with the tyres the
    /// wheels stand on: a wheel weighs little, and stepped freely under its spring for a thirtieth of a second it is
    /// centimetres off before the road holds it, the spring's force with it.
    pub fn drive(&mut self, world: &mut World) -> Vec<(JointId, DVec3)> {
        let turned = self.follow(world, FOLLOWS);
        self.push_steering(world);
        let (Some(out), Some(frame)) = (&mut self.out, world.pose(self.frame)) else { return turned };
        let pull = frame.rotation.inverse() * world.settings().gravity;
        let moves: Vec<(f64, f64)> = self.struts.iter().zip(&out.slides).map(|(s, &j)| s.travel(world, j)).collect();
        for (i, (s, (row, set))) in self.struts.iter().zip(&mut out.springs).enumerate() {
            let (z, _) = moves.get(i).copied().unwrap_or((s.free, 0.0));
            let mut force = s.push.at(z) + s.lean.dot(pull);
            for t in self.ties.iter().filter(|t| t.on == i) {
                let (z, rate) = moves.get(t.by).copied().unwrap_or((t.from, 0.0));
                force -= t.stiffness * (z - t.from) + t.damping * rate;
            }
            let ([load, moment], stand) = (s.load(world, &frame), s.path.at(z));
            force += load.dot(stand.strays) + moment.dot(stand.spin);
            let stiffness = kn_math::det::max(s.push.fall(z), SOFTEST * s.stiffness);
            let least = FELT * 0.01 * s.stiffness;
            let was = world.external_row_position(*row).map_or(0.0, |x| -*set * x);
            if (force - was).abs() > least || (stiffness - *set).abs() > FELT * s.stiffness {
                *set = stiffness;
                world.set_external_row(*row, s.spring(stiffness, force));
            }
        }
        turned
    }

    /// Puts the vehicle back: its linkages' parts where its wheels' travels put them, moving as those travel, its frame
    /// and wheels going on as they were. Returns the kinetic energy the exchange took. The vehicle's momentum stays.
    ///
    /// # Errors
    ///
    /// [`ReduceError::Not`] where it is not reduced, [`ReduceError::NoTravel`] where a wheel has gone where its linkage
    /// cannot, [`ReduceError::Swap`] where the world refused; it stays reduced.
    pub fn restore(&mut self, world: &mut World) -> Result<Joules, ReduceError> {
        self.follow(world, 0.0);
        let (Some(out), Some(frame)) = (&self.out, world.pose(self.frame)) else { return Err(ReduceError::Not) };
        let (carry, turn) = world.velocity(self.frame).ok_or(ReduceError::Not)?;
        let moves: Vec<(f64, f64)> = self.struts.iter().zip(&out.slides).map(|(s, &j)| s.travel(world, j)).collect();
        let mut placed = Vec::new();
        for (g, stood) in self.groups.iter().zip(&out.stood) {
            let steered = g.steered();
            let of = |&s: &usize| moves.get(s).copied().unwrap_or_default();
            let (travels, rates): (Vec<f64>, Vec<f64>) = g.struts.iter().map(of).unzip();
            let hub = g.struts.first().and_then(|&s| self.struts.get(s)).map(|s| s.hub).ok_or(ReduceError::Not)?;
            let (poses, twists) = moving(&steered, stood, &travels, &rates).ok_or(ReduceError::NoTravel(hub))?;
            for ((&body, pose), v) in g.bodies.iter().zip(&poses).zip(&twists) {
                let pose = frame.compose(pose);
                let arm = pose.position - frame.position;
                let velocity = carry + turn.cross(arm) + frame.rotation * v.carry;
                placed.push(Placed { body, pose, velocity, spin: turn + frame.rotation * v.turn });
            }
        }
        let Some(mut out) = self.out.take() else { return Err(ReduceError::Not) };
        for (row, _) in out.springs.drain(..) {
            world.remove_external_row(row);
        }
        for (row, _) in self.groups.iter_mut().flat_map(|g| &mut g.steers).filter_map(|s| s.felt.take()) {
            world.remove_external_row(row);
        }
        match world.swap_back(out.swapped, &placed) {
            Ok(lost) => Ok(lost),
            Err((why, swapped)) => {
                self.out = Some(Out { swapped, ..out });
                self.springs(world)?;
                self.feel(world)?;
                Err(ReduceError::Swap(why))
            }
        }
    }

    /// What is left of the parts for the frame to carry, with them standing at `stood` in its axes: their mass, first
    /// moment and inertia less the carriers' own and the loads those carry. A part whose inertia is all in its wheel's
    /// travel leaves a little less than none about some axis, which is none.
    fn frame_load(&self, stood: &[Vec<Pose>]) -> Payload {
        let (mut mass, mut moment, mut about) = (0.0, DVec3::ZERO, DMat3::ZERO);
        let mut add = |m: f64, at: DVec3, own: DMat3| {
            mass += m;
            moment += at * m;
            about += own + spread(at) * m;
        };
        for (g, poses) in self.groups.iter().zip(stood) {
            for (k, (part, pose)) in g.linkage.parts.iter().zip(poses).enumerate() {
                let r = DMat3::from_quat(pose.rotation);
                if g.linkage.hubs.iter().all(|h| h.part != k) {
                    add(part.mass, pose.position, r * DMat3::from_diagonal(part.inertia) * r.transpose());
                }
            }
            for (h, s) in g.linkage.hubs.iter().zip(g.struts.iter().filter_map(|&s| self.struts.get(s))) {
                if let Some(pose) = poses.get(h.part) {
                    add(-s.load, pose.transform_point(s.load_at()), DMat3::ZERO);
                }
            }
        }
        if mass <= 0.0 {
            return Payload::NONE;
        }
        let centre = moment / mass;
        let own = about - spread(centre) * mass;
        let (principal, axes) = kn_math::symmetric_eigen((own + own.transpose()) * 0.5);
        let inertia = axes * DMat3::from_diagonal(principal.max(DVec3::ZERO)) * axes.transpose();
        Payload { mass: Kilograms::new(mass), centre, inertia: (inertia + inertia.transpose()) * 0.5 }
    }
}

impl Strut {
    /// The slide that stands in for its linkage, its carrier at `carrier` in the frame's axes: through its hinge, along
    /// its travel.
    pub(super) fn slide(&self, carrier: &Pose) -> JointDesc {
        let point = carrier.transform_point(self.point);
        let limits = Some([self.push.first, self.push.end()].map(|z| Meters::new(z - self.free)));
        let along = DQuat::from_rotation_arc(DVec3::X, self.axis);
        let mut desc = JointDesc::new(JointKind::Slider { limits }, DVec3::ZERO, self.point, DVec3::X);
        desc.anchor_parent = point - self.axis * (point.dot(self.reads) - self.free);
        desc.frame_parent = along;
        desc.frame_child = (carrier.rotation.inverse() * along).normalize();
        desc
    }

    /// Its spring and damper as a row on its slide, pushing `force` where the slide is now.
    fn spring(&self, stiffness: f64, force: f64) -> ExternalKind {
        let (least, most) = (-MOST, MOST);
        ExternalKind::Compliant { stiffness, damping: self.damping, position: -force / stiffness, least, most }
    }

    /// What its wheel did to its carrier at their hinge over the last step, in the vehicle's axes: the force, N, and
    /// the moment, N·m.
    pub(super) fn load(&self, world: &World, frame: &Pose) -> [DVec3; 2] {
        let Some((load, at)) = world.joint_load(self.hub).zip(world.joint_frame(self.hub)) else {
            return [DVec3::ZERO; 2];
        };
        [load.force, load.moment].map(|v| frame.rotation.inverse() * (at.rotation * v) * self.sign)
    }

    /// Its wheel's travel and how fast it goes, by its slide.
    pub(super) fn travel(&self, world: &World, slide: JointId) -> (f64, f64) {
        match world.joint_motion(slide) {
            Some(JointMotion::Sliding { travel, rate }) => (self.free + travel.value(), rate.value()),
            _ => (self.free, 0.0),
        }
    }
}

/// Where a linkage's parts stand, from where they `stood`, with its hubs at `travels`, and how they move as those
/// travel at `rates`.
fn moving(linkage: &Linkage, stood: &[Pose], travels: &[f64], rates: &[f64]) -> Option<(Vec<Pose>, Vec<Twist>)> {
    let poses = linkage.at(stood, travels)?;
    let motions = linkage.motions(&poses)?;
    let mut out = vec![Twist::default(); poses.len()];
    for (v, rate) in motions.iter().zip(rates) {
        for (sum, t) in out.iter_mut().zip(v) {
            sum.turn += t.turn * *rate;
            sum.carry += t.carry * *rate;
        }
    }
    Some((poses, out))
}

/// `(r · r) 1 − r rᵀ`: a point mass's inertia about the origin, by its mass.
fn spread(r: DVec3) -> DMat3 {
    DMat3::from_diagonal(DVec3::splat(r.dot(r))) - DMat3::from_cols(r * r.x, r * r.y, r * r.z)
}
