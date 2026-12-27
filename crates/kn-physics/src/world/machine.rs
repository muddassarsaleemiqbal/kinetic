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
//! ([`islands`]). They step side by side on the pool's threads, and each solves its system again only for its own rows. One that
//! is nothing but shafts on a housing is solved in their speeds alone ([`axles`]).

use kn_articulation::{JointKind, JointPlace, JointPos, Parent};
use kn_body::Pose;
use kn_body::profile::phase;
use kn_implicit::{BodyDesc, BodyState, JointDesc, Kind, Solver};
use kn_math::DVec3;
use kn_structure::JointLoad;
use rayon::prelude::*;

use super::World;
use super::step::Whose;

mod axles;
mod back;
mod islands;
mod parted;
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
    /// A body has added mass, or is slowed by what is round it and by itself.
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
    /// What the world was when it was last looked at, its external rows aside, with its trees' sleep; and what its rows were.
    of: Option<((u64, u64, u64), Vec<bool>)>,
    #[serde(default)]
    rows: u64,
    /// Whether it took the last step, all of it, and what kept some machine from it.
    stepped: bool,
    refused: Option<MachineRefusal>,
    /// The world's trees that the step being made has had apart from its own solver, while that has the rest.
    aside: parted::Aside,
}

/// Whose the coming step is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Taken {
    /// The world's own solver's.
    Own,
    /// The world's own, but for the machines that have made it already.
    Rest,
    /// The machine solver's, and made.
    Whole,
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
    /// Each external row's machine and its place among its rows; `None` for one of a machine that is not here.
    row: Vec<Option<(usize, usize)>>,
}

/// One machine, apart from every other.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Island {
    works: Works,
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
    /// Where its rows are written for its solver, which gives the last step's back in their place.
    #[serde(skip)]
    rows: Vec<kn_implicit::External>,
    /// Whether it sits the part of a step being made out, another's by its pace (`world/paced.rs`).
    #[serde(skip)]
    out: bool,
}

/// What a machine is solved by.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
enum Works {
    /// Every body and joint an unknown.
    Whole(Box<Solver>),
    /// Its shafts' speeds.
    Axles(axles::Axles),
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
    /// Whether the solver has something slowing it ([`kn_articulation::Link::damping`]).
    slowed: bool,
}

/// A hinge's angle or a slider's travel, with its rate.
fn coordinate(l: &kn_articulation::Link) -> Option<(f64, f64)> {
    match l.q {
        JointPos::Angle(q) | JointPos::Travel(q) => Some((q, l.qd.x)),
        _ => None,
    }
}

impl Machine {
    /// Each tree's machine, where this took the last step of it.
    pub(super) fn seated(&self) -> &[Option<usize>] {
        self.built.as_ref().map_or(&[], |b| &b.seats.tree)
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

    /// Whether the machine solver took the last step, every machine of the world.
    #[must_use]
    pub fn on_machine_solver(&self) -> bool {
        self.machine.as_ref().is_some_and(|m| m.stepped)
    }

    /// What kept the machine solver from the last step, or from the first of the world's machines that it does not take, where the
    /// world was told to use it.
    #[must_use]
    pub fn machine_refusal(&self) -> Option<MachineRefusal> {
        self.machine.as_ref().and_then(|m| m.refused)
    }

    /// The step on the machine solver, if there is one, of every machine of the world that it takes: its contacts found and
    /// its sleepers woken, its loads and breaks still to come ([`World::machine_finish`]).
    pub(super) fn machine_step(&mut self) -> Taken {
        let Some(mut machine) = self.machine.take() else { return Taken::Own };
        phase("machine.look", || self.look_over(&mut machine));
        let last = core::mem::take(&mut machine.aside);
        let taken = match (machine.built.as_mut(), machine.refused) {
            (None, _) => Taken::Own,
            (Some(built), None) => {
                self.machine_parts(built);
                // The other solver plans afresh when it is next asked.
                self.lone.planned = false;
                let asleep = self.sleepers();
                self.planned = Some((asleep, self.edits, self.structure()));
                Taken::Whole
            }
            (Some(built), Some(_)) => {
                machine.aside = self.step_aside(built, &last);
                Taken::Rest
            }
        };
        machine.stepped = taken == Taken::Whole;
        self.machine = Some(machine);
        taken
    }

    /// The step on the machine solver, those of each length by themselves where some have a pace of their own (`world/paced.rs`): what the
    /// world's step is for them is then as long, and the impulses kept between steps are brought to it and back.
    fn machine_parts(&mut self, built: &mut Built) {
        if self.paced.is_empty() {
            built.islands.iter_mut().for_each(|i| i.out = false);
            return self.machine_substeps(built);
        }
        let touched: Vec<bool> = built.islands.iter().map(|i| !i.touches.is_empty()).collect();
        self.take_turns(&built.seats.tree, &touched);
        let mut lengths = self.paced.turns.clone();
        lengths.sort_unstable();
        lengths.dedup();
        let (outer, step) = (self.sitting.take(), self.settings.step);
        for n in lengths.into_iter().filter(|&n| n > 0) {
            self.sit_by_pace(built, n, outer.as_deref());
            let was = (self.substeps_now, self.contact_scale, self.impulse_step);
            if n > 1 {
                self.settings.step = step * f64::from(n);
                self.spread_forces(n);
            }
            self.machine_substeps(built);
            if n > 1 {
                self.settings.step = step;
                (self.substeps_now, self.contact_scale) = (was.0, was.1);
                let kept = if was.2 > 0.0 { was.2 } else { self.settings.substep_length(1).value() };
                self.stretch(kept / self.impulse_step);
                self.impulse_step = kept;
            }
            let aside = core::mem::take(&mut self.paced.aside);
            self.rise(&aside);
        }
        self.sitting = outer;
    }

    /// Sits out every awake tree of `built` but those whose step is `n` of the world's, with those of `outer`.
    fn sit_by_pace(&mut self, built: &mut Built, n: u32, outer: Option<&[bool]>) {
        let turn = |t: usize| self.paced.turns.get(t).copied().unwrap_or(1);
        let here = built.seats.tree.iter().enumerate().filter(|(_, on)| on.is_some()).map(|(t, _)| t);
        let aside: Vec<usize> = here.filter(|&t| turn(t) != n).collect();
        self.paced.now = n;
        self.call_out(built);
        let outer = outer.unwrap_or_default().iter().enumerate().filter(|(_, sits)| **sits).map(|(t, _)| t);
        let all: Vec<usize> = aside.iter().copied().chain(outer).collect();
        self.sit_out(&all);
        self.paced.aside = aside;
    }

    /// Marks the machines of `built` that sit the part of the step being made out.
    fn call_out(&self, built: &mut Built) {
        for island in &mut built.islands {
            let turn = |p: &Part| self.paced.turns.get(p.tree).copied().unwrap_or(1);
            island.out = island.bodies.first().is_some_and(|p| turn(p) != self.paced.now);
        }
    }

    /// The step's substeps on the machine solver: as many as the world's own would take for what turns fast or strikes, its
    /// contacts found again at each where it would, and what is left split finer where something was set turning faster still
    /// (`World::general_substeps`).
    fn machine_substeps(&mut self, built: &mut Built) {
        let (count, mut refind) = phase("machine.count", || {
            // What is nothing but steady shafts splits no step, and is not looked at for it.
            let steady = |i: &Island| matches!(&i.works, Works::Axles(axles) if axles.steady());
            let among = built.islands.iter().any(steady).then(|| {
                let trees = built.islands.iter().filter(|i| !steady(i)).flat_map(|i| i.bodies.iter().map(|p| p.tree));
                let mut trees: Vec<usize> = trees.collect();
                trees.sort_unstable();
                trees.dedup();
                trees
            });
            let needed = self.substeps_needed(among.as_deref().map_or(Whose::All, Whose::Among));
            debug_assert_eq!(needed, self.substeps_needed(Whose::All), "a shaft taken for steady splits the step");
            needed
        });
        let most = self.settings.substeps.max(1) * super::step::MAX_SPLIT;
        (self.substeps_now, self.contact_scale) = (count, 1.0);
        let (mut left, mut first) = (count, true);
        while left > 0 {
            let h = self.settings.substep_length(self.substeps_now).value();
            self.rescale_impulses(h);
            if refind && !first {
                self.detect_contacts();
                // Those found now may tie two machines together.
                if !(self.share_touches(built) || self.make_anew(built, true)) {
                    break;
                }
            }
            if !(self.step_apart(built, h) || self.make_anew(built, false)) {
                break;
            }
            (left, first) = (left - 1, false);
            let mut turn =
                if left > 0 && 2 * self.substeps_now <= most { self.fastest_turn(Whose::All) * h } else { 0.0 };
            while turn > kn_articulation::MAX_TURN && 2 * self.substeps_now <= most {
                (self.substeps_now, left, refind, turn) = (2 * self.substeps_now, 2 * left, true, 0.5 * turn);
            }
        }
    }

    /// The working copy made again of the world as it stands, what is the same in it `kept` as it is; whether it could be.
    fn make_anew(&mut self, built: &mut Built, kept: bool) -> bool {
        let old = core::mem::replace(built, Built { islands: Vec::new(), seats: Seats::default() });
        // Those that only sit this part of the step out are still machines of it.
        let aside = core::mem::take(&mut self.paced.aside);
        aside.iter().for_each(|&t| self.set_asleep(t, false));
        let anew = self.machines(kept.then_some(old)).0;
        aside.iter().for_each(|&t| self.set_asleep(t, true));
        self.paced.aside = aside;
        let Some(mut anew) = anew else { return false };
        if !self.paced.turns.is_empty() {
            self.call_out(&mut anew);
        }
        *built = anew;
        true
    }

    /// Every machine a step of `h` on, side by side, and back in the world; `false` where one was lost ([`World::take_back`]).
    fn step_apart(&mut self, built: &mut Built, h: f64) -> bool {
        // A thread takes whole machines, some tens of bodies at the least.
        let bodies: usize = built.islands.iter().map(|i| i.bodies.len()).sum();
        let each = (GRAIN * built.islands.len()).div_ceil(bodies.max(1));
        let unsettled = |built: &Built| built.islands.iter().map(|i| i.works.unsettled()).sum::<u64>();
        let was = unsettled(built);
        let (world, seats) = (&*self, &built.seats);
        let machines = built.islands.par_iter_mut().with_min_len(each).filter(|i| !i.out);
        phase("machine.solve", || {
            machines.for_each_init(axles::Desk::default, |desk, island| match &mut island.works {
                Works::Axles(axles) => world.turn(axles, &island.own, seats, desk, h),
                Works::Whole(_) => world.step_whole(island, seats, h),
            });
        });
        self.unsettled += unsettled(built) - was;
        phase("machine.back", || self.take_back(built, h))
    }

    /// A number for what may keep the solver from a machine and is no edit of the world's structure: which bodies something slows or
    /// loads, and which joints are locked, yield, have a ball's stops or rub by their load.
    fn kept_from(&self) -> u64 {
        let on = |sum: u64, key: usize| {
            let key = u64::try_from(key).unwrap_or(u64::MAX);
            (sum ^ key.wrapping_add(1)).wrapping_mul(0x9E37_79B9_7F4A_7C15).rotate_left(29)
        };
        let part = |sum: u64, keys: &mut dyn Iterator<Item = usize>| on(keys.fold(sum, on), usize::MAX - 1);
        let sum = part(0, &mut self.added.keys().copied());
        let sum = part(sum, &mut self.damping.keys().copied());
        let sum = part(sum, &mut self.locks.keys().copied());
        let sum = part(sum, &mut self.yielding.keys().copied());
        let sum = part(sum, &mut self.ball_stops.keys().copied());
        part(sum, &mut self.bearings.keys().copied())
    }

    /// Makes the working copy anew if the world has changed since it was made, and says what keeps the solver from any machine of it.
    fn look_over(&self, machine: &mut Machine) {
        let rows = self.active.tie_edits;
        let of = (self.structure() - rows, self.moves, self.kept_from());
        let alike = machine.of.as_ref().is_some_and(|(was, _)| *was == of);
        let same = alike
            && core::mem::replace(&mut machine.rows, rows) == rows
            && machine.of.as_ref().is_some_and(|(_, asleep)| self.sleep_as(asleep));
        // A touch between two machines makes them one from here on.
        if !(same && machine.built.as_mut().is_none_or(|b| self.share_touches(b))) {
            machine.rows = rows;
            // Rows that came or went, as a tyre's do on rough ground, or a thing that fell asleep leave the others their solvers.
            let old = machine.built.take().filter(|_| alike);
            (machine.built, machine.refused) = self.machines(old);
            machine.of = Some((of, self.sleepers()));
        }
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
