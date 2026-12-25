//! A machine of shafts, each a body alone on a hinge to something that stands still, solved in their speeds alone
//! ([`kn_implicit::Shafts`]): an engine and its driveline on a stand have four or five, tied by some twenty five rows, which as bodies
//! and hinges are sixty unknowns and more.
//!
//! What the bearings carry is not solved for but read from the motion after it, by Newton's and Euler's laws for each shaft:
//! what its bearing puts on it is what its change of motion asks for beyond what else bore on it.

use kn_articulation::{ExternalEntry, ExternalSide, JointKind, JointPlace, Link};
use kn_body::{Place, Si};
use kn_implicit::{Given, Law, Shaft, ShaftRow, Shafts};
use kn_math::{DQuat, DVec3, det};
use kn_structure::JointLoad;

use super::{PASSES, Part, Seats, World, coordinate, rows};

/// The most shafts solved so: beyond, a dense matrix costs more than the sparse one of the whole machine.
const MOST: usize = 24;

/// The shafts of a machine.
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Axles {
    axles: Vec<Axle>,
    /// What each of its rows did over the last step.
    given: Vec<Given>,
    /// How many of its steps ran out of passes before they settled.
    unsettled: u64,
    /// Whether nothing of it reads an angle, so that it splits no step however fast it turns ([`World::mark_steady`]).
    #[serde(default)]
    steady: bool,
}

/// A shaft of a machine, by its place among the machine's joints.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
struct Axle {
    joint: usize,
    tree: usize,
    /// Its axis and the bearing on it, world.
    axis: DVec3,
    at: DVec3,
    /// Its angle and its rate as the last step ended, and what its bearing bore over it.
    motion: (f64, f64),
    load: JointLoad,
}

/// What a thread works on, machine after machine.
#[derive(Default)]
pub(super) struct Desk {
    shafts: Shafts,
    turning: Vec<Shaft>,
    ties: Vec<ShaftRow>,
    borne: Vec<Borne>,
}

/// What bears on a shaft beside its bearing, about its centre of mass: a force, a moment, and the part of what its bearing bears that
/// goes along its axis.
#[derive(Clone, Copy, Default)]
struct Borne {
    force: DVec3,
    moment: DVec3,
    along: f64,
}

impl Axles {
    pub(super) fn external(&self, i: usize) -> Given {
        self.given.get(i).copied().unwrap_or_default()
    }

    pub(super) fn motion(&self, k: usize) -> (f64, f64) {
        self.axles.get(k).map_or((0.0, 0.0), |a| a.motion)
    }

    /// Whether the shaft on tree `tree` turns at a finite rate.
    pub(super) fn stands(&self, tree: usize) -> bool {
        self.axles.iter().filter(|a| a.tree == tree).all(|a| a.motion.0.is_finite() && a.motion.1.is_finite())
    }

    /// Whether every shaft turns at a finite rate.
    pub(super) fn all_stand(&self) -> bool {
        self.axles.iter().all(|a| a.motion.0.is_finite() && a.motion.1.is_finite())
    }

    /// See [`World::mark_steady`].
    pub(super) const fn steady(&self) -> bool {
        self.steady
    }

    pub(super) const fn unsettled(&self) -> u64 {
        self.unsettled
    }

    /// What the bearing of joint `k` put on its shaft over the last step, in the shaft's joint frame.
    pub(super) fn load(&self, k: usize) -> JointLoad {
        self.axles.get(k).map_or_else(JointLoad::default, |a| a.load)
    }
}

impl World {
    /// The machine of `bodies` and `joints` (each with its place in the machine) as shafts, if it is nothing else: `held` by a coupling
    /// or a touch it is not.
    pub(super) fn axles(&self, bodies: &[Part], joints: &[(usize, usize)], held: bool) -> Option<Axles> {
        if held || bodies.is_empty() || bodies.len() > MOST || joints.len() != bodies.len() {
            return None;
        }
        let axles: Option<Vec<_>> = joints.iter().map(|&(j, _)| self.axle(j)).collect();
        Some(Axles { axles: axles?, given: Vec::new(), unsettled: 0, steady: false })
    }

    /// Notes of the shafts `on` under the rows `own` whether each spins on its own axis in balance and every row acts through their joints:
    /// a row's sides stay on what they were made on, so it stands while the machine does.
    pub(super) fn mark_steady(&self, on: &mut Axles, own: &[usize]) {
        let through = |e: &ExternalEntry| e.sides.iter().flatten().all(|s| matches!(s, ExternalSide::Dof { .. }));
        on.steady = on.axles.iter().all(|a| self.on_axle(a).is_some_and(|(l, _)| l.spins_on_its_axis()))
            && own.iter().filter_map(|&i| self.externals.get(i)).all(through);
    }

    /// Joint `joint` as a bearing: a hinge without stops or spring, a body alone on it, on something that does not move.
    fn axle(&self, joint: usize) -> Option<Axle> {
        let j = self.joints.get(joint)?;
        let JointPlace::Tree { tree, link: 0 } = j.place else { return None };
        let links = &self.trees.get(tree)?.links;
        let alone = links.len() == 1 && links.first()?.riders.is_empty() && links.first()?.damping == Si::ZERO;
        let free = matches!(j.desc.kind, JointKind::Hinge { limits: None })
            && j.desc.compliance.angular_stiffness.value() == 0.0;
        if !alone || !free || matches!(self.bodies.get(j.parent)?.place, Place::Link { .. }) {
            return None;
        }
        let from = self.pose_of(j.parent);
        let axis = from.rotation * j.desc.frame_parent * DVec3::X;
        let at = from.transform_point(j.desc.anchor_parent);
        Some(Axle { joint, tree, axis, at, motion: (0.0, 0.0), load: JointLoad::default() })
    }

    /// The link on `axle`, and its centre of mass from the bearing.
    fn on_axle(&self, axle: &Axle) -> Option<(&Link, DVec3)> {
        let l = self.trees.get(axle.tree)?.links.first()?;
        Some((l, l.pose.position - axle.at))
    }

    /// A step of `h` of the machine `on` of shafts under the world's rows `own`.
    pub(super) fn turn(&self, on: &mut Axles, own: &[usize], seats: &Seats, desk: &mut Desk, h: f64) {
        let Desk { shafts, turning, ties, borne } = desk;
        let Axles { axles, given, unsettled, .. } = on;
        turning.clear();
        turning.extend(axles.iter().map(|a| self.turning(a).unwrap_or_default()));
        let of = |i: usize| self.externals.get(i);
        let at = |i: usize| seats.row.get(i).copied().flatten().map_or(0, |r| r.1);
        ties.clear();
        ties.extend(own.iter().filter_map(|&i| of(i)).map(|e| ShaftRow {
            ends: {
                let [a, b, c] = &e.sides;
                let end = |s: &Option<ExternalSide>| self.end(axles, seats, s.as_ref()?);
                [end(a), end(b), end(c)]
            },
            law: self.law_on(e, h, at),
            partner: e.partner.map(at),
        }));
        given.clear();
        given.extend(own.iter().filter_map(|&i| of(i)).map(|e| rows::was(e, h)));
        // Its bearings' own dry friction, a row each that starts from rest on it.
        for (k, a) in axles.iter().enumerate() {
            let rub = h * self.joints.get(a.joint).map_or(0.0, |j| j.desc.friction.torque.value());
            if rub > 0.0 {
                let law = Law { least: -rub, most: rub, ..Law::default() };
                ties.push(ShaftRow { ends: [Some((k, 1.0)), None, None], law, partner: None });
                given.push(Given::default());
            }
        }
        *unsettled += u64::from(!shafts.step(turning, (ties, given), h, PASSES));
        self.bear(axles, own.iter().filter_map(|&i| of(i)), (ties, given), borne);
        for ((a, s), b) in axles.iter_mut().zip(turning.iter()).zip(borne.iter()) {
            self.settle(a, s, b, h);
        }
    }

    /// The shaft on `axle` for the coming step: its inertia about the axis, and the moment that its weight, the forces on it and its
    /// drive put about it.
    fn turning(&self, axle: &Axle) -> Option<Shaft> {
        let (l, out) = self.on_axle(axle)?;
        let j = self.joints.get(axle.joint)?;
        let own = j.desc.frame_child * DVec3::X;
        let force = self.settings.gravity * l.mass + l.force;
        Some(Shaft {
            inertia: (l.inertia * own).dot(own) + l.mass * out.cross(axle.axis).length_squared(),
            effort: axle.axis.dot(out.cross(force) + l.torque) + j.drive,
            fall: j.drive_damping,
            damping: j.desc.compliance.angular_damping.value(),
            rate: coordinate(l)?.1,
        })
    }

    /// The shaft a row's side acts on, and the moment about its axis that a unit of the row puts on it; `None` for one that stands
    /// still.
    fn end(&self, axles: &[Axle], seats: &Seats, side: &ExternalSide) -> Option<(usize, f64)> {
        match *side {
            ExternalSide::Dof { joint, j } => Some((seats.joint(joint)?.1, j.x)),
            ExternalSide::Body { body, .. } => {
                let k = self.axle_of(seats, body)?;
                let axle = axles.get(k)?;
                let (_, out) = self.on_axle(axle)?;
                let (force, moment) = self.wrench(side)?;
                Some((k, axle.axis.dot(out.cross(force) + moment)))
            }
        }
    }

    /// The shaft that world body `body` is.
    fn axle_of(&self, seats: &Seats, body: usize) -> Option<usize> {
        let Place::Link { tree, .. } = self.bodies.get(body)?.place else { return None };
        seats.joint(self.trees.get(tree)?.links.first()?.joint?.0).map(|j| j.1)
    }

    /// The force of a unit of a row on the body of its side, and its moment about the body's centre.
    fn wrench(&self, side: &ExternalSide) -> Option<(DVec3, DVec3)> {
        let ExternalSide::Body { body, force, local, moment } = *side else { return None };
        Some((force, (self.pose_of(body).rotation * local).cross(force) + moment))
    }

    /// What the rows put on each shaft over the step, as impulses.
    fn bear<'a>(
        &self,
        axles: &[Axle],
        own: impl Iterator<Item = &'a ExternalEntry>,
        (ties, given): (&[ShaftRow], &[Given]),
        borne: &mut Vec<Borne>,
    ) {
        borne.clear();
        borne.resize(axles.len(), Borne::default());
        let mut ran = 0;
        for ((e, tie), g) in own.zip(ties).zip(given) {
            ran += 1;
            for (side, &(k, gear)) in e.sides.iter().zip(&tie.ends).filter_map(|(s, e)| s.as_ref().zip(e.as_ref())) {
                let Some(b) = borne.get_mut(k) else { continue };
                match self.wrench(side) {
                    Some((force, moment)) => {
                        b.force += force * g.impulse;
                        b.moment += moment * g.impulse;
                    }
                    // Through the joint, from what it hangs on.
                    None => b.along += gear * g.impulse,
                }
            }
        }
        for (tie, g) in ties.iter().zip(given).skip(ran) {
            if let Some(b) = tie.ends.iter().flatten().next().and_then(|&(k, _)| borne.get_mut(k)) {
                b.along += g.impulse;
            }
        }
    }

    /// Turns `axle` for `h` as fast as `shaft` came out, and reads what its bearing bore.
    fn settle(&self, axle: &mut Axle, shaft: &Shaft, borne: &Borne, h: f64) {
        let Some(((l, out), j)) = self.on_axle(axle).zip(self.joints.get(axle.joint)) else { return };
        let Some((q, was)) = coordinate(l) else { return };
        let (axis, rate) = (axle.axis, shaft.rate);
        axle.motion = (q + h * rate, rate);
        let (sin, cos) = det::sin_cos(0.5 * h * rate);
        let half = axis * sin;
        let by = DQuat::from_xyzw(half.x, half.y, half.z, cos);
        let turned = by * l.pose.rotation;
        let force = (axis.cross(by * out) * rate - axis.cross(out) * was) * (l.mass / h)
            - self.settings.gravity * l.mass
            - l.force
            - borne.force / h;
        let own = l.inertia * (j.desc.frame_child * DVec3::X);
        let moment =
            (turned * own * rate - l.pose.rotation * own * was) / h + out.cross(force) - l.torque - borne.moment / h;
        let [early, late] = shaft.drags(h);
        let along = j.drive + (borne.along - early * was - late * rate) / h;
        let moment = moment + axis * (along - axis.dot(moment));
        let inv = (turned * j.desc.frame_child).inverse();
        axle.load = JointLoad { force: inv * force, moment: inv * moment };
    }
}
