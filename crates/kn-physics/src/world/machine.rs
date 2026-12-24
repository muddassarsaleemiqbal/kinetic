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
//!
//! **Apart.** What no joint, coupling, row or touch ties together is a machine of its own, with a solver of its own
//! ([`islands`]). They step side by side on the pool's threads, and each solves its system again only for its own rows.

use kn_articulation::{JointKind, JointPlace, JointPos, Parent};
use kn_body::{Pose, Si};
use kn_implicit::{BodyDesc, BodyState, JointDesc, Kind, Solver};
use kn_math::DVec3;
use kn_structure::JointLoad;
use rayon::prelude::*;

use super::World;

mod back;
mod islands;
mod rows;
mod touches;
mod welds;
/// The most a step's system is solved again for a row that changed sides: a car sliding on four tyres settles in
/// three to six, a box struck at 1 m/s by another that slides on the ground in 23. A step that ran out of them is counted
/// ([`World::unsettled`]).
const PASSES: usize = 60;

/// The bodies from which the factorisation is shared among the threads of the pool it runs in.
const SHARED: usize = 200;

/// The bodies worth a thread's while, in machines that step side by side.
const GRAIN: usize = 32;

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

/// The working copy of a world's machines.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Built {
    islands: Vec<Island>,
    seats: Seats,
}

/// Where the world's parts are among the machines.
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct Seats {
    /// Each awake tree's machine.
    tree: Vec<Option<usize>>,
    /// Each moving body's seat.
    body: Vec<Option<Seat>>,
    /// Each joint's machine and its joint there.
    joint: Vec<Option<(usize, usize)>>,
    /// Each external row's machine and its place among its rows, as last lent.
    row: Vec<(usize, usize)>,
}

/// One machine, apart from every other.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Island {
    solver: Solver,
    /// Each moving model body's tree and link, and its mass and inertia as the solver has them.
    bodies: Vec<Part>,
    /// The world bodies that stand still and that its joints hang on, and each's model body.
    still: Vec<(usize, usize)>,
    /// Its joints and its couplings in the world, and each joint's model joint.
    joints: Vec<(usize, usize)>,
    couplings: Vec<usize>,
    /// The external rows on it and the touching pairs, by their places in the world's lists, as last lent.
    own: Vec<usize>,
    touches: Vec<usize>,
    /// Its rows as last put to the solver, kept for their storage.
    rows: Vec<kn_implicit::External>,
}

/// Where a moving world body is: its machine, its model body there, and where on it (off its own origin only where it is
/// welded into a composite).
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
struct Seat {
    island: usize,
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
    /// Where the world last had it and how it moved there: while it still does, the solver goes on from its own ([`World::lend`]).
    told: Option<(Pose, kn_body::Sv)>,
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
            self.machine_substeps(built);
            // The other solver plans afresh when it is next asked.
            self.lone.planned = false;
            let asleep = self.trees.iter().map(|t| t.asleep).collect();
            self.planned = Some((asleep, self.edits, self.structure()));
        }
        let stepped = machine.stepped;
        self.machine = Some(machine);
        stepped
    }

    /// The step's substeps on the machine solver: as many as the world's own would take for what turns fast or strikes, its
    /// contacts found again at each where it would, and what is left split finer where something was set turning faster still
    /// (`World::general_substeps`).
    fn machine_substeps(&mut self, built: &mut Built) {
        let (mut count, mut refind) = self.substeps_needed();
        let most = self.settings.substeps.max(1) * super::step::MAX_SPLIT;
        let h = self.settings.substep_length(count).value();
        let mut nods = built.islands.iter().map(|i| i.solver.gyroscope_needs(h)).fold(1.0, kn_math::det::max);
        while nods > 1.0 && 2 * count <= most {
            (count, nods) = (2 * count, 0.5 * nods);
        }
        (self.substeps_now, self.contact_scale) = (count, 1.0);
        let (mut left, mut first) = (count, true);
        while left > 0 {
            let h = self.settings.substep_length(self.substeps_now).value();
            self.rescale_impulses(h);
            if refind && !first {
                self.detect_contacts();
                // Those found now may tie two machines together.
                if !(self.share(built) || self.make_anew(built)) {
                    break;
                }
            }
            if !(self.step_apart(built, h) || self.make_anew(built)) {
                break;
            }
            (left, first) = (left - 1, false);
            let mut turn = if left > 0 && 2 * self.substeps_now <= most { self.fastest_turn() * h } else { 0.0 };
            while turn > kn_articulation::MAX_TURN && 2 * self.substeps_now <= most {
                (self.substeps_now, left, refind, turn) = (2 * self.substeps_now, 2 * left, true, 0.5 * turn);
            }
        }
    }

    /// The working copy made again of the world as it stands; whether it could be.
    fn make_anew(&self, built: &mut Built) -> bool {
        self.machines().is_some_and(|anew| {
            *built = anew;
            true
        })
    }

    /// Every machine a step of `h` on, side by side, and back in the world; `false` where one was lost ([`World::take_back`]).
    fn step_apart(&mut self, built: &mut Built, h: f64) -> bool {
        // A thread takes whole machines, some tens of bodies at the least.
        let bodies: usize = built.islands.iter().map(|i| i.bodies.len()).sum();
        let each = (GRAIN * built.islands.len()).div_ceil(bodies.max(1));
        let unsettled = |built: &Built| built.islands.iter().map(|i| i.solver.stats().unsettled).sum::<u64>();
        let was = unsettled(built);
        let (world, seats) = (&*self, &built.seats);
        built.islands.par_iter_mut().with_min_len(each).for_each(|island| {
            island.solver.set_step(h);
            world.lend(island, seats);
            island.solver.step();
        });
        self.unsettled += unsettled(built) - was;
        self.take_back(built, h)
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
        // A row or a touch between two machines makes them one from here on.
        let apart = same && machine.built.as_mut().is_none_or(|b| self.share(b));
        if !apart {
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
        self.machines().ok_or(MachineRefusal::Joint)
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

/// A joint of the model between the model bodies `on`, each with where on it the joint's own body is, its coordinate at `start`; `None` for one
/// the solver has no rows for.
fn joint(d: &kn_articulation::JointDesc, on: [(usize, Pose); 2], start: Option<f64>) -> Option<JointDesc> {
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
        parent: on[0].0,
        child: on[1].0,
        kind,
        anchor_parent: on[0].1.transform_point(d.anchor_parent),
        frame_parent: on[0].1.rotation * d.frame_parent,
        anchor_child: on[1].1.transform_point(d.anchor_child),
        frame_child: on[1].1.rotation * d.frame_child,
        stiffness,
        damping,
        friction,
        limits,
        start: start.unwrap_or(f64::NAN),
    })
}
