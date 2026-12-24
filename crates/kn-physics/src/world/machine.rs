//! A machine stepped whole by the implicit machine solver (`kn-implicit`), where the world was told to
//! ([`World::set_machine_solver`]).
//!
//! The world's own solver takes a jointed machine as trees whose loops are closed by rows, and solves an island's rows
//! as one dense block. That is right for a chain or a pile, but a machine is mostly loops: a car on double wishbones has
//! twelve, and its block of 121 rows, found again each step, cost ten times what one sparse factorisation of the whole
//! machine costs, every body and joint an unknown (docs/decisions.md §1318: 1.44 ms a step against 0.14).
//!
//! **What stays.** The world's books are the only ones: its trees hold every place and speed before and after a step,
//! its joints their loads, its rows their impulses. The solver is a working copy, built when the world's structure
//! changes and given the trees' places at each step's start, so everything a user reads, moves, drives or adds works
//! as it did.
//!
//! **What it takes.** Trees of hinges, sliders and balls, tight, with springs, stops, friction and drives; ratio
//! couplings; contacts ([`touches`]); external rows but those along a line or by their mean ([`rows`]). Welded parts
//! are one body of it, as they are one link of the world's trees ([`welds`]). A step in which anything hangs on a rope, is
//! locked or has a part of another kind is the world's own solver's. What sleeps stands
//! still in it, as it does in the other: which one stepped is [`World::on_machine_solver`],
//! and what kept the other from it [`World::machine_refusal`].

use kn_articulation::{JointKind, JointPlace, JointPos, Parent};
use kn_body::{Place, Pose, Si};
use kn_implicit::{BodyDesc, BodyState, CouplingDesc, JointDesc, Kind, Model, Solver};
use kn_math::DVec3;
use kn_structure::JointLoad;

use super::World;

mod back;
mod rows;
mod touches;
mod welds;
/// The most a step's system is solved again for a row that changed sides: a car sliding on four tyres settles in
/// three to six.
const PASSES: usize = 12;

/// The bodies from which the factorisation is shared among the threads of the pool it runs in.
const SHARED: usize = 200;

/// What a world holds that the machine solver has no rows for, so that its own takes the step.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MachineRefusal {
    /// There is a rope.
    Rope,
    /// A joint is locked, yields, or has a ball's stops.
    Held,
    /// A body has added mass or a damping of its own.
    Fluid,
    /// A joint is of a kind it has not: a loose pin, a bushing, a weld that closes a loop, a ball with dry friction.
    Joint,
    /// A coupling is compliant.
    Coupling,
    /// An external row goes along a line, or by its mean.
    Row,
}

/// The world's machine solver.
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Machine {
    /// The working copy, and the structure and the sleep it was made of; `None` where there is none or the world is
    /// not one it takes.
    built: Option<Built>,
    kept: Option<MachineRefusal>,
    /// What the world was when it was last looked at, with its trees' sleep.
    of: Option<(u64, u64, Vec<bool>)>,
    /// Whether it took the last step, and what kept it from it.
    stepped: bool,
    refused: Option<MachineRefusal>,
}

/// The working copy of a world's machine.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Built {
    solver: Solver,
    /// Each model body's world body, its place, and its mass and inertia as the solver has them.
    bodies: Vec<Part>,
    /// Each world body's seat in the model, and each world joint's model joint.
    body_of: Vec<Option<Seat>>,
    joint_of: Vec<Option<usize>>,
    /// Each model coupling's world coupling.
    couplings: Vec<usize>,
    /// The rows as last put to the solver, kept for their storage, and each's world row.
    rows: Vec<kn_implicit::External>,
}

/// Where a world body is in the model: its model body, and where on it (off its own origin only where it is welded into a
/// composite).
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
struct Seat {
    body: usize,
    on: Pose,
}

/// A moving part of the machine.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
struct Part {
    tree: usize,
    link: usize,
    /// Its model body.
    body: usize,
    mass: f64,
    inertia: DVec3,
}

/// A hinge's angle or a slider's travel, with its rate.
fn coordinate(l: &kn_articulation::Link) -> Option<(f64, f64)> {
    match l.q {
        JointPos::Angle(q) | JointPos::Travel(q) => Some((q, l.qd.x)),
        _ => None,
    }
}

impl World {
    /// Lets the implicit machine solver step this world whole, each step that it can (`machine.rs`), or no longer. Its
    /// answer is not the other solver's bit for bit; both are the same machine to their order.
    pub fn set_machine_solver(&mut self, on: bool) {
        if on != self.machine.is_some() {
            self.machine = on.then(Box::default);
            self.lone.planned = false;
        }
    }

    /// Whether the machine solver took the last step.
    #[must_use]
    pub fn on_machine_solver(&self) -> bool {
        self.machine.as_ref().is_some_and(|m| m.stepped)
    }

    /// What kept the machine solver from the last step, where the world was told to use it.
    #[must_use]
    pub fn machine_refusal(&self) -> Option<MachineRefusal> {
        self.machine.as_ref().and_then(|m| m.refused)
    }

    /// The whole step on the machine solver, if there is one and it takes the world as it stands: its contacts found and
    /// its sleepers woken, its loads and breaks still to come ([`World::machine_finish`]).
    pub(super) fn machine_step(&mut self) -> bool {
        let Some(mut machine) = self.machine.take() else { return false };
        machine.refused = self.machine_refuses(&mut machine);
        machine.stepped = machine.refused.is_none();
        if let Some(built) = machine.built.as_mut().filter(|_| machine.stepped) {
            let substeps = self.settings.substeps.max(1);
            let h = self.settings.substep_length(substeps).value();
            built.solver.set_step(h);
            for _ in 0..substeps {
                self.lend(built);
                built.solver.step();
                self.take_back(built, h);
            }
            (self.substeps_now, self.contact_scale, self.impulse_step) = (substeps, 1.0, h);
            // The other solver plans afresh when it is next asked.
            self.lone.planned = false;
            let asleep = self.trees.iter().map(|t| t.asleep).collect();
            self.planned = Some((asleep, self.edits, self.structure()));
        }
        let stepped = machine.stepped;
        self.machine = Some(machine);
        stepped
    }

    /// What keeps the machine solver from the world as it stands; its working copy is made anew if the world has changed.
    fn machine_refuses(&self, machine: &mut Machine) -> Option<MachineRefusal> {
        if !self.ropes.is_empty() {
            return Some(MachineRefusal::Rope);
        }
        if !self.externals.iter().all(rows::taken) {
            return Some(MachineRefusal::Row);
        }
        let of = (self.structure(), self.moves);
        let same = machine.of.as_ref().is_some_and(|(s, m, asleep)| {
            (*s, *m) == of && asleep.iter().copied().eq(self.trees.iter().map(|t| t.asleep))
        });
        if !same {
            (machine.built, machine.kept) = match self.build() {
                Ok(built) => (Some(built), None),
                Err(why) => (None, Some(why)),
            };
            machine.of = Some((of.0, of.1, self.trees.iter().map(|t| t.asleep).collect()));
        }
        machine.kept
    }

    /// The working copy of the world's machine, or what in it the solver does not take.
    fn build(&self) -> Result<Built, MachineRefusal> {
        if !(self.locks.is_empty() && self.yielding.is_empty() && self.ball_stops.is_empty()) {
            return Err(MachineRefusal::Held);
        }
        if self.couplings.iter().any(|c| c.compliant.is_some()) {
            return Err(MachineRefusal::Coupling);
        }
        let mut links = self.trees.iter().filter(|t| !t.asleep).flat_map(|t| &t.links);
        if links.any(|l| l.added != Si::ZERO || l.damping != Si::ZERO) {
            return Err(MachineRefusal::Fluid);
        }
        self.model().ok_or(MachineRefusal::Joint)
    }

    /// The working copy, `None` where a joint of it is not one the solver has rows for.
    fn model(&self) -> Option<Built> {
        let mut model = Model::default();
        let mut bodies = Vec::new();
        let mut body_of = vec![None; self.bodies.len()];
        for (ti, tree) in self.trees.iter().enumerate().filter(|(_, t)| !t.asleep) {
            for (li, l) in tree.links.iter().enumerate() {
                let body = model.bodies.len();
                *body_of.get_mut(l.body)? = Some(Seat { body, on: Pose::IDENTITY });
                for r in &l.riders {
                    *body_of.get_mut(r.body)? = Some(Seat { body, on: r.offset });
                }
                bodies.push(Part { tree: ti, link: li, body, mass: l.mass, inertia: l.inertia });
                model.bodies.push(moving(l.mass, l.inertia, l.pose));
            }
        }
        let mut joint_of = vec![None; self.joints.len()];
        for (ji, j) in self
            .joints
            .iter()
            .enumerate()
            .filter(|(_, j)| !matches!(j.place, JointPlace::Broken | JointPlace::Welded { .. }))
        {
            // Between two that stand still it moves nothing.
            let awake = |b: usize| body_of.get(b).copied().flatten().is_some_and(|s: Seat| s.body < bodies.len());
            if !awake(j.parent) && !awake(j.child) {
                continue;
            }
            for b in [j.parent, j.child] {
                self.still_body(b, &mut body_of, &mut model)?;
            }
            let at = |b: usize| body_of.get(b).copied().flatten();
            let link = match j.place {
                JointPlace::Tree { tree, link } => self.trees.get(tree)?.links.get(link).and_then(coordinate),
                _ => None,
            };
            *joint_of.get_mut(ji)? = Some(model.joints.len());
            model.joints.push(joint(&j.desc, (at(j.parent)?, at(j.child)?), link.map(|(q, _)| q))?);
        }
        for e in self.externals.iter().flat_map(|e| e.sides.iter().flatten()) {
            if let kn_articulation::ExternalSide::Body { body, .. } = *e {
                self.still_body(body, &mut body_of, &mut model)?;
            }
        }
        let mut couplings = Vec::new();
        for (ci, c) in self.couplings.iter().enumerate().filter(|(_, c)| !c.terms.is_empty()) {
            let on = |j: usize| joint_of.get(j).copied().flatten();
            if c.terms.iter().all(|&(j, _)| on(j).is_none()) {
                continue;
            }
            let terms: Option<Vec<_>> = c.terms.iter().map(|&(j, r)| Some((on(j)?, r))).collect();
            model.couplings.push(CouplingDesc { terms: terms?, rest: c.rest });
            couplings.push(ci);
        }
        let settings = kn_implicit::Settings {
            step: self.settings.step.value(),
            gravity: self.settings.gravity,
            passes: PASSES,
            cargo: false,
            sleep: false,
            // Handing a car's few columns to other threads costs more than they do.
            shares: usize::from(bodies.len() < SHARED),
            ..kn_implicit::Settings::default()
        };
        let mut solver = Solver::new(&model, settings);
        solver.set_track_reactions(true);
        Some(Built { solver, bodies, body_of, joint_of, couplings, rows: Vec::new() })
    }

    /// Gives body `b`, which stands still, a body of the model if it has none yet: a static one, or a sleeper. `None` if it is
    /// gone.
    fn still_body(&self, b: usize, body_of: &mut [Option<Seat>], model: &mut Model) -> Option<()> {
        let slot = body_of.get_mut(b)?;
        if slot.is_none() {
            if matches!(self.bodies.get(b)?.place, Place::Removed) {
                return None;
            }
            *slot = Some(Seat { body: model.bodies.len(), on: Pose::IDENTITY });
            model.bodies.push(BodyDesc { fixed: true, ..moving(0.0, DVec3::ZERO, self.pose_of(b)) });
        }
        Some(())
    }
}

/// A moving body of the model: it meets nothing there.
fn moving(mass: f64, inertia: DVec3, pose: Pose) -> BodyDesc {
    BodyDesc {
        mass,
        inertia,
        position: pose.position,
        rotation: pose.rotation,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: kn_geom::Shape::Sphere { radius: kn_units::Meters::new(0.0) },
        friction: 0.0,
        group: 1,
        fixed: false,
        collides: false,
    }
}

/// A joint of the model between seats `at`, its coordinate at `start`; `None` for one the solver has no rows for.
fn joint(d: &kn_articulation::JointDesc, at: (Seat, Seat), start: Option<f64>) -> Option<JointDesc> {
    let c = &d.compliance;
    let (turning, sliding) = (
        (c.angular_stiffness.value(), c.angular_damping.value(), d.friction.torque.value()),
        (c.linear_stiffness.value(), c.linear_damping.value(), d.friction.force.value()),
    );
    let (kind, limits, (stiffness, damping, friction)) = match d.kind {
        JointKind::Hinge { limits } => (Kind::Hinge, limits.map(|l| l.map(kn_units::Radians::value)), turning),
        JointKind::Slider { limits } => (Kind::Slider, limits.map(|l| l.map(kn_units::Meters::value)), sliding),
        // Its rows hold no dry friction.
        JointKind::Ball if turning.2 == 0.0 => (Kind::Ball, None, turning),
        _ => return None,
    };
    Some(JointDesc {
        parent: at.0.body,
        child: at.1.body,
        kind,
        anchor_parent: at.0.on.transform_point(d.anchor_parent),
        frame_parent: at.0.on.rotation * d.frame_parent,
        anchor_child: at.1.on.transform_point(d.anchor_child),
        frame_child: at.1.on.rotation * d.frame_child,
        stiffness,
        damping,
        friction,
        limits,
        start: start.unwrap_or(f64::NAN),
    })
}
