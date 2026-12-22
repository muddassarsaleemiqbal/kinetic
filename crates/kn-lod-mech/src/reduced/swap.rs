//! The exchange itself, and the reduced tree's forces while it stands in for its vehicle.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    Compliance, Drive, JointDesc, JointId, JointKind, JointMotion, Payload, Placed, Pose, StandIn, World,
};
use kn_units::{Joules, Kilograms, Meters, NewtonSecondsPerMeter, Newtons, NewtonsPerMeter};

use super::{Group, Out, ReduceError, ReducedTree, Strut};
use crate::linkage::Twist;

/// The least a slide's force changes by, as a share of its spring's over a centimetre: less than this wakes nothing.
const FELT: f64 = 1e-3;

impl ReducedTree {
    /// Puts the reduced tree in the vehicle's place: its linkages' parts out of the world, a slide on each wheel. Returns
    /// the kinetic energy the parts had in motions of their own, which it cannot carry. The vehicle's momentum stays.
    ///
    /// # Errors
    ///
    /// [`ReduceError::Not`] where it is reduced already, [`ReduceError::Swap`] where a part is in use (a rope, an
    /// external row) or a joint has broken since; the world is unchanged.
    pub fn reduce(&mut self, world: &mut World) -> Result<Joules, ReduceError> {
        let frame = world.pose(self.frame).filter(|_| self.out.is_none()).ok_or(ReduceError::Not)?;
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
        let lost = swapped.energy();
        self.out = Some(Out { swapped, slides, stood });
        self.drive(world);
        Ok(lost)
    }

    /// Sets the forces of its slides past their springs' straight lines, for the coming step: call it before each step
    /// while the vehicle is reduced.
    pub fn drive(&self, world: &mut World) {
        let (Some(out), Some(frame)) = (&self.out, world.pose(self.frame)) else { return };
        let pull = frame.rotation.inverse() * world.settings().gravity;
        let moves: Vec<(f64, f64)> = self.struts.iter().zip(&out.slides).map(|(s, &j)| s.travel(world, j)).collect();
        for (i, (s, &slide)) in self.struts.iter().zip(&out.slides).enumerate() {
            let (z, _) = moves.get(i).copied().unwrap_or((s.free, 0.0));
            let mut force = s.push.at(z) - s.stiffness * (s.free - z) + s.lean.dot(pull);
            for t in self.ties.iter().filter(|t| t.on == i) {
                let (z, rate) = moves.get(t.by).copied().unwrap_or((t.from, 0.0));
                force -= t.stiffness * (z - t.from) + t.damping * rate;
            }
            force += s.side(world, &frame) * s.bend.at(z);
            let least = FELT * 0.01 * s.stiffness;
            let was = world.joint_drive(slide).unwrap_or(0.0);
            if (force - was).abs() > least {
                let drive = Drive::Force { force: Newtons::new(force), damping: NewtonSecondsPerMeter::new(0.0) };
                world.set_joint_drive(slide, drive);
            }
        }
    }

    /// Puts the vehicle back: its linkages' parts where its wheels' travels put them, moving as those travel, its frame
    /// and wheels going on as they were. Returns the kinetic energy the exchange took. The vehicle's momentum stays.
    ///
    /// # Errors
    ///
    /// [`ReduceError::Not`] where it is not reduced, [`ReduceError::NoTravel`] where a wheel has gone where its linkage
    /// cannot, [`ReduceError::Swap`] where the world refused; it stays reduced.
    pub fn restore(&mut self, world: &mut World) -> Result<Joules, ReduceError> {
        let (Some(out), Some(frame)) = (&self.out, world.pose(self.frame)) else { return Err(ReduceError::Not) };
        let (carry, turn) = world.velocity(self.frame).ok_or(ReduceError::Not)?;
        let moves: Vec<(f64, f64)> = self.struts.iter().zip(&out.slides).map(|(s, &j)| s.travel(world, j)).collect();
        let mut placed = Vec::new();
        for (g, stood) in self.groups.iter().zip(&out.stood) {
            let of = |&s: &usize| moves.get(s).copied().unwrap_or_default();
            let (travels, rates): (Vec<f64>, Vec<f64>) = g.struts.iter().map(of).unzip();
            let hub = g.struts.first().and_then(|&s| self.struts.get(s)).map(|s| s.hub).ok_or(ReduceError::Not)?;
            let (poses, twists) = g.moving(stood, &travels, &rates).ok_or(ReduceError::NoTravel(hub))?;
            for ((&body, pose), v) in g.bodies.iter().zip(&poses).zip(&twists) {
                let pose = frame.compose(pose);
                let arm = pose.position - frame.position;
                let velocity = carry + turn.cross(arm) + frame.rotation * v.carry;
                placed.push(Placed { body, pose, velocity, spin: turn + frame.rotation * v.turn });
            }
        }
        let Some(out) = self.out.take() else { return Err(ReduceError::Not) };
        match world.swap_back(out.swapped, &placed) {
            Ok(lost) => Ok(lost),
            Err((why, swapped)) => {
                self.out = Some(Out { swapped, ..out });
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
    fn slide(&self, carrier: &Pose) -> JointDesc {
        let point = carrier.transform_point(self.point);
        let limits = Some([self.push.first, self.push.end()].map(|z| Meters::new(z - self.free)));
        let along = DQuat::from_rotation_arc(DVec3::X, self.axis);
        let mut desc = JointDesc::new(JointKind::Slider { limits }, DVec3::ZERO, self.point, DVec3::X);
        desc.anchor_parent = point - self.axis * (point.dot(self.reads) - self.free);
        desc.frame_parent = along;
        desc.frame_child = (carrier.rotation.inverse() * along).normalize();
        desc.with_compliance(Compliance {
            linear_stiffness: NewtonsPerMeter::new(self.stiffness),
            linear_damping: NewtonSecondsPerMeter::new(self.damping),
            ..Compliance::default()
        })
    }

    /// How hard its wheel pushed it across the vehicle over the last step, N, by its hinge's load along its axle, which
    /// the wheel's turning does not turn.
    fn side(&self, world: &World, frame: &Pose) -> f64 {
        let Some((load, at)) = world.joint_load(self.hub).zip(world.joint_frame(self.hub)) else { return 0.0 };
        load.force.x * (at.rotation * DVec3::X).dot(frame.rotation * self.across)
    }

    /// Its wheel's travel and how fast it goes, by its slide.
    fn travel(&self, world: &World, slide: JointId) -> (f64, f64) {
        match world.joint_motion(slide) {
            Some(JointMotion::Sliding { travel, rate }) => (self.free + travel.value(), rate.value()),
            _ => (self.free, 0.0),
        }
    }
}

impl Group {
    /// Where its parts stand, from where they `stood`, with its hubs at `travels`, and how they move as those travel at
    /// `rates`.
    fn moving(&self, stood: &[Pose], travels: &[f64], rates: &[f64]) -> Option<(Vec<Pose>, Vec<Twist>)> {
        let poses = self.linkage.at(stood, travels)?;
        let motions = self.linkage.motions(&poses)?;
        let mut out = vec![Twist::default(); poses.len()];
        for (v, rate) in motions.iter().zip(rates) {
            for (sum, t) in out.iter_mut().zip(v) {
                sum.turn += t.turn * *rate;
                sum.carry += t.carry * *rate;
            }
        }
        Some((poses, out))
    }
}

/// `(r · r) 1 − r rᵀ`: a point mass's inertia about the origin, by its mass.
fn spread(r: DVec3) -> DMat3 {
    DMat3::from_diagonal(DVec3::splat(r.dot(r))) - DMat3::from_cols(r * r.x, r * r.y, r * r.z)
}
