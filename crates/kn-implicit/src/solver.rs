//! The solver: built once from a model (welds merged, joints and ropes as row groups, the factor's pattern found),
//! then stepped (`step`), with the reads a caller needs between steps.

use kn_geom::Shape;
use kn_math::{DMat3, DQuat, DVec3};

use crate::body::{Body, Light, Member, combine, merge};
use crate::cargo::CargoState;
use crate::external::{External, Given};
use crate::kkt::{Factor, Pattern};
use crate::layout;
use crate::model::{BodyDesc, Kind, Model, Settings};
use crate::pair::PairState;
use crate::rope::{Node, Rope, Span};
use crate::rows::{BODIES, Contact, Frames, Joint, Joints, Rows, State, Surface, Unit};

/// One reaction load acting on a body (world frame): its point of application, force (N), and moment (N·m).
#[derive(Clone, Copy, Debug, Default)]
pub struct ReactionLoad {
    /// World point of application, m.
    pub at: DVec3,
    /// World force on the body, N.
    pub force: DVec3,
    /// World moment on the body about `at`, N·m.
    pub moment: DVec3,
}

/// Pre-built per-body adjacency index of joints, ground contacts, and pair contacts for O(degree) reaction queries.
#[derive(Clone, Debug, Default)]
pub struct ReactionIndex {
    pub(crate) joints: Vec<Vec<usize>>,
    pub(crate) ground: Vec<Vec<usize>>,
    pub(crate) pairs: Vec<Vec<usize>>,
}

/// What a row group is.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) enum Owner {
    /// A joint, by solver joint.
    Joint(usize),
    /// A coupling, by index.
    Coupling(usize),
    /// A rope span: rope, span.
    Span(usize, usize),
    /// An external row, or two sharing an ellipse, that join more than one body, by unit.
    External(usize),
}

/// A coupling: its terms (solver joint, ratio) and the value held.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Coupling {
    pub terms: Vec<(usize, f64)>,
    pub rest: f64,
}

/// Work and time of the steps so far. The times are the machine's clock, in no save: two runs alike save the same bytes.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Stats {
    /// Steps taken.
    pub steps: u64,
    /// Factorisations (one a pass).
    pub factorisations: u64,
    /// Of the factorisations, partial re-factorisations.
    pub partial: u64,
    /// Columns the partial re-factorisations redid, summed.
    pub redone: u64,
    /// Pivots raised to the floor, summed.
    pub raised: u64,
    /// Steps that ran out of passes before their external rows had settled.
    pub unsettled: u64,
    /// Seconds spent building rows and blocks.
    #[serde(skip)]
    pub assemble: f64,
    /// Seconds spent factorising.
    #[serde(skip)]
    pub factor: f64,
    /// Seconds spent in solves and the rest of a step.
    #[serde(skip)]
    pub rest: f64,
}

/// Reusable per-step scratch buffers (zero heap allocations in the hot tick loop).
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Scratch {
    pub free: Vec<(DVec3, DVec3)>,
    pub x: Vec<f64>,
    pub dx: Vec<f64>,
    pub vel: Vec<(DVec3, DVec3)>,
    /// The pair sweeps' biased-pass velocities, which loose bodies move by (`pair/face.rs`); empty when no pair
    /// contact was solved this step.
    pub moving: Vec<(DVec3, DVec3)>,
    /// What articulated bodies move by beyond the velocity they keep: the deep contacts' push (`step/relax.rs`);
    /// empty when no contact was deeper than its slop this step.
    pub push: Vec<(DVec3, DVec3)>,
    pub before: Vec<(DVec3, DQuat)>,
    pub old_contacts: Vec<Contact>,
    pub old_kkt: Vec<(DVec3, DVec3)>,
    pub stiffen_k: Vec<(f64, f64)>,
    /// Pass-0 body diagonal blocks (mass + inertia + stiffen) and momentum RHS, reused across active-set passes.
    #[serde(with = "kn_save::array::vec")]
    pub base_diag: Vec<[f64; 36]>,
    pub base_rhs: Vec<[f64; 6]>,
    /// Per-body flag set by `check_contacts` when a body's folded contact matrix block changed since last pass.
    pub body_dirty: Vec<bool>,
    pub check_vel: Vec<(DVec3, DVec3)>,
    /// The velocities the external rows' lines are laid at (`step/check.rs`).
    pub trial: Vec<(DVec3, DVec3)>,
    /// How light each body is as the step begins, for the rows on it.
    pub light: Vec<Light>,
    pub body_off: Vec<bool>,
    pub solved_c: Vec<([f64; 3], DVec3)>,
    /// Each joint's geometry at its bodies' poses, as the last step left it or this one began (`step/assemble.rs`).
    #[serde(skip)]
    pub frames: Vec<Frames>,
}

/// The implicit machine solver.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Solver {
    pub(crate) settings: Settings,
    pub(crate) bodies: Vec<Body>,
    pub(crate) members: Vec<Member>,
    pub(crate) joints: Vec<Joint>,
    /// Each model joint's solver joint (none for welds and joints inside a welded group).
    pub(crate) joint_of: Vec<Option<usize>>,
    pub(crate) couplings: Vec<Coupling>,
    pub(crate) ropes: Vec<Rope>,
    /// The bodies that something round them slows as they move, each with its six by six of it (`Solver::set_drag`).
    #[serde(default)]
    pub(crate) drags: Vec<(usize, [[f64; 6]; 6])>,
    /// The caller's rows, what each did last, and how the system takes them (`rows/external.rs`).
    pub(crate) externals: Vec<External>,
    pub(crate) given: Vec<Given>,
    pub(crate) units: Vec<Unit>,
    /// The lowest of the moving bodies each body's joints join it with.
    pub(crate) joined: Vec<usize>,
    /// The hinge each body goes round on, in its own frame (`motion.rs`).
    pub(crate) axles: Vec<Option<DVec3>>,
    /// The bodies that turn fast in this step, in their order: few of a machine's many (`step/spin.rs`).
    pub(crate) fast: Vec<crate::step::Fast>,
    pub(crate) surfaces: Vec<Surface>,
    pub(crate) contacts: Vec<Contact>,
    pub(crate) pairs: PairState,
    pub(crate) cargo: CargoState,
    /// Each body's group in the system (none for a fixed or loose body).
    pub(crate) group_of: Vec<Option<usize>>,
    /// The row groups, each with what it is.
    pub(crate) rows: Vec<(Rows, Owner)>,
    /// By row group: its drive as last filled (free row, effort).
    pub(crate) drives: Vec<Option<(usize, f64)>>,
    /// By row group: whether the last active-set check changed it, so the next pass fills it again.
    pub(crate) dirty: Vec<bool>,
    pub(crate) pattern: Pattern,
    pub(crate) factor: Factor,
    pub(crate) scratch: Scratch,
    pub(crate) track_reactions: bool,
    pub(crate) stats: Stats,
    pub(crate) time: f64,
}

/// The moving bodies among `list`, each once, at most six.
pub(crate) fn moving(list: &[usize], bodies: &[Body]) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::new();
    for &i in list {
        if bodies.get(i).is_some_and(|b| !b.fixed) && !out.contains(&i) && out.len() < BODIES {
            out.push(i);
        }
    }
    out
}

impl Solver {
    /// A solver for `model`.
    #[must_use]
    pub fn new(model: &Model, settings: Settings) -> Self {
        let (bodies, members) = merge(model);
        let mut joints = Vec::new();
        let mut joint_of = vec![None; model.joints.len()];
        for (ji, d) in model.joints.iter().enumerate() {
            let (Some(ma), Some(mb)) = (members.get(d.parent), members.get(d.child)) else { continue };
            if d.kind == Kind::Fixed || ma.group == mb.group {
                continue;
            }
            let mut j = Joint {
                carries: [1.0; 2],
                a: ma.group,
                b: mb.group,
                kind: d.kind,
                aa: ma.at + ma.rot * d.anchor_parent,
                fa: ma.rot * d.frame_parent,
                ab: mb.at + mb.rot * d.anchor_child,
                fb: mb.rot * d.frame_child,
                stiffness: d.stiffness,
                damping: d.damping,
                friction: d.friction.max(0.0),
                limits: d.limits,
                zero: 0.0,
                q: if d.start.is_finite() { d.start } else { 0.0 },
                qd: 0.0,
                drive: 0.0,
                drive_damping: 0.0,
                limit: 0,
                fric: 0,
                q_hold: 0.0,
                turned: false,
                group: 0,
                force: DVec3::ZERO,
                reaction_at: DVec3::ZERO,
                reaction_force: DVec3::ZERO,
                reaction_moment: DVec3::ZERO,
            };
            j.reaction_at = j.anchor_world(&bodies);
            let (raw, _) = j.measure(&bodies);
            j.zero = if d.start.is_finite() { d.start - raw } else { 0.0 };
            j.q = raw + j.zero;
            j.qd = j.measure(&bodies).1;
            j.q_hold = j.q;
            if j.friction > 0.0 && j.qd.abs() > 1e-6 {
                j.fric = if j.qd > 0.0 { -1 } else { 1 };
            }
            if let Some(slot) = joint_of.get_mut(ji) {
                *slot = Some(joints.len());
            }
            joints.push(j);
        }
        let couplings = model
            .couplings
            .iter()
            .map(|c| Coupling {
                terms: c
                    .terms
                    .iter()
                    .filter_map(|&(j, r)| joint_of.get(j).copied().flatten().map(|j| (j, r)))
                    .collect(),
                rest: c.rest,
            })
            .collect();
        let ropes = build_ropes(model, &members, &bodies);
        let jointed_pairs: Vec<(usize, usize)> = joints.iter().map(|j| (j.a, j.b)).collect();
        let pairs = PairState::new(&bodies, &jointed_pairs);
        let surfaces = find_surfaces(&bodies);
        let mut solver = Self {
            settings,
            bodies,
            members,
            joints,
            joint_of,
            couplings,
            ropes,
            externals: Vec::new(),
            drags: Vec::new(),
            given: Vec::new(),
            units: Vec::new(),
            joined: Vec::new(),
            axles: Vec::new(),
            fast: Vec::new(),
            surfaces,
            contacts: Vec::new(),
            pairs,
            cargo: CargoState::default(),
            group_of: Vec::new(),
            rows: Vec::new(),
            drives: Vec::new(),
            dirty: Vec::new(),
            pattern: Pattern::default(),
            factor: Factor::new(&Pattern::default(), Vec::new()),
            scratch: Scratch::default(),
            track_reactions: false,
            stats: Stats::default(),
            time: 0.0,
        };
        solver.lay_out();
        solver
    }

    /// The system's groups (moving articulated bodies, then row groups) and the factor's pattern.
    pub(crate) fn lay_out(&mut self) {
        let mut connected = vec![false; self.bodies.len()];
        let mut sets = kn_math::UnionFind::new(self.bodies.len());
        let moves = |i: usize| self.bodies.get(i).is_some_and(|b| !b.fixed);
        for j in &self.joints {
            if moves(j.a) && moves(j.b) {
                sets.join(j.a, j.b);
            }
            if let Some(c) = connected.get_mut(j.a) {
                *c = true;
            }
            if let Some(c) = connected.get_mut(j.b) {
                *c = true;
            }
        }
        self.joined = (0..self.bodies.len()).map(|i| sets.find(i)).collect();
        self.axles = layout::axles(self.bodies.len(), &self.joints);
        layout::carried(&self.bodies, &mut self.joints);
        // A rim the rope has left stays with its rope's bodies, so taking it back joins no new body to the system.
        for rope in &self.ropes {
            for n in rope.nodes.iter().chain(&rope.off) {
                if let Some(c) = connected.get_mut(n.body) {
                    *c = true;
                }
            }
        }
        let joints = Joints { joints: &self.joints, of: &self.joint_of };
        for i in self.units.iter().flat_map(|u| u.named(&self.externals, &self.members, joints)) {
            if let Some(c) = connected.get_mut(i) {
                *c = true;
            }
        }
        let mut groups = 0;
        let keep_loose = !self.pairs.active;
        self.group_of = self
            .bodies
            .iter()
            .enumerate()
            .map(|(i, b)| {
                let in_kkt = !b.fixed && (keep_loose || connected.get(i).copied().unwrap_or(false));
                in_kkt.then(|| {
                    groups += 1;
                    groups - 1
                })
            })
            .collect();
        self.lay_out_rows(groups);
    }

    /// The row groups (joints, couplings, the ropes' spans as their paths stand) after the `groups` moving bodies, and
    /// the factor's pattern; laid out again when a rope's path changes (`rope/path.rs`), its bodies' groups kept.
    pub(crate) fn lay_out_rows(&mut self, groups: usize) {
        let mut dims = vec![6; groups];
        let spans: usize = self.ropes.iter().map(|r| r.spans.len()).sum();
        let mut rows = Vec::with_capacity(self.joints.len() + self.couplings.len() + spans + self.units.len());
        for (ji, j) in self.joints.iter_mut().enumerate() {
            let list = moving(&[j.a, j.b], &self.bodies);
            if !list.is_empty() {
                j.group = rows.len();
                rows.push((Rows::new(&list, j.rows()), Owner::Joint(ji)));
            }
        }
        for (ci, c) in self.couplings.iter().enumerate() {
            let ends: Vec<usize> =
                c.terms.iter().filter_map(|&(j, _)| self.joints.get(j)).flat_map(|j| [j.a, j.b]).collect();
            let list = moving(&ends, &self.bodies);
            if !list.is_empty() {
                rows.push((Rows::new(&list, 1), Owner::Coupling(ci)));
            }
        }
        for (ri, rope) in self.ropes.iter_mut().enumerate() {
            for si in 0..rope.spans.len() {
                let mut ends: Vec<usize> = rope.nodes.iter().skip(si).take(2).map(|n| n.body).collect();
                if si > 0
                    && matches!(
                        rope.nodes.get(si).map(|n| n.place),
                        Some(crate::model::RopePlace::Rim { slip_friction: Some(_), .. })
                    )
                    && let Some(prev) = rope.nodes.get(si - 1)
                {
                    ends.push(prev.body);
                }
                let list = moving(&ends, &self.bodies);
                if let (false, Some(span)) = (list.is_empty(), rope.spans.get_mut(si)) {
                    span.group = rows.len();
                    rows.push((Rows::new(&list, 1), Owner::Span(ri, si)));
                }
            }
        }
        let groups = self.unit_groups();
        for u in &mut self.units {
            u.group = u.group.map(|k| rows.len() + k);
        }
        rows.extend(groups);
        let first = dims.len();
        let mut edges = Vec::new();
        let mut sign = vec![1.0; first];
        for (k, (r, _)) in rows.iter().enumerate() {
            dims.push(r.n);
            sign.push(-1.0);
            for &b in r.bodies.iter().take(r.nb) {
                if let Some(g) = self.group_of.get(b).copied().flatten() {
                    edges.push((first + k, g));
                }
            }
        }
        self.pattern = Pattern::new(dims, &edges);
        let shares = match self.settings.shares {
            0 => rayon::current_num_threads(),
            n => n,
        };
        self.pattern.split(shares);
        self.factor = Factor::new(&self.pattern, sign);
        self.drives = vec![None; rows.len()];
        self.dirty = vec![true; rows.len()];
        self.rows = rows;
    }

    /// How many steps in place of one of `h` its fastest gyroscope needs, for its turn to be neither damped nor fed (`step/spin.rs`); a loose
    /// body has none.
    #[must_use]
    pub fn gyroscope_needs(&self, h: f64) -> f64 {
        let held = self.bodies.iter().zip(&self.group_of).filter(|(b, g)| g.is_some() && !b.fixed && !b.asleep);
        held.map(|(b, _)| crate::step::spin::needs(b, h)).fold(1.0, kn_math::det::max)
    }

    /// Sets joint `joint`'s drive: `effort` (N or N m) at zero rate, falling by `damping` per unit rate.
    pub fn set_drive(&mut self, joint: usize, effort: f64, damping: f64) {
        if let Some(j) = self.solver_joint(joint).and_then(|j| self.joints.get_mut(j)) {
            j.drive = effort;
            j.drive_damping = damping.max(0.0);
        }
    }

    fn solver_joint(&self, joint: usize) -> Option<usize> {
        self.joint_of.get(joint).copied().flatten()
    }

    /// Joint `joint`'s free coordinate and its rate (zeros for a weld or a ball).
    #[must_use]
    pub fn joint_motion(&self, joint: usize) -> (f64, f64) {
        self.solver_joint(joint).and_then(|j| self.joints.get(j)).map_or((0.0, 0.0), |j| (j.q, j.qd))
    }

    /// Model body `i`'s position and rotation.
    #[must_use]
    pub fn body_pose(&self, i: usize) -> (DVec3, DQuat) {
        let Some(m) = self.members.get(i) else { return (DVec3::ZERO, DQuat::IDENTITY) };
        let Some(b) = self.bodies.get(m.group) else { return (DVec3::ZERO, DQuat::IDENTITY) };
        (b.x + b.q * m.at, b.q * m.rot)
    }

    /// Model body `i`'s velocity at its origin and its angular velocity.
    #[must_use]
    pub fn body_velocity(&self, i: usize) -> (DVec3, DVec3) {
        let (p, _) = self.body_pose(i);
        self.members
            .get(i)
            .and_then(|m| self.bodies.get(m.group))
            .map_or((DVec3::ZERO, DVec3::ZERO), |b| (b.point_velocity(p), b.w))
    }

    /// The widest gap between the two anchors of any joint, m.
    #[must_use]
    pub fn widest_gap(&self) -> f64 {
        self.joints.iter().map(|j| self.gap(j)).fold(0.0, f64::max)
    }

    /// Model joint `joint`'s gap between its anchors (off its axis, for a slider), m; 0 for a weld.
    #[must_use]
    pub fn joint_gap(&self, joint: usize) -> f64 {
        self.solver_joint(joint).and_then(|j| self.joints.get(j)).map_or(0.0, |j| self.gap(j))
    }

    fn gap(&self, j: &Joint) -> f64 {
        let (Some(a), Some(b)) = (self.bodies.get(j.a), self.bodies.get(j.b)) else { return 0.0 };
        let d = (b.x + b.q * j.ab) - (a.x + a.q * j.aa);
        match j.kind {
            Kind::Slider => {
                let axis = a.q * j.fa * DVec3::X;
                (d - axis * d.dot(axis)).length()
            }
            _ => d.length(),
        }
    }

    /// Kinetic energy plus gravity's potential, J: each body's own, cargo merged onto a carrier counted with its own body.
    #[must_use]
    pub fn energy(&self) -> f64 {
        let g = self.settings.gravity;
        self.bodies
            .iter()
            .filter(|b| !b.fixed)
            .map(|b| {
                let w = b.q.conjugate() * b.w;
                0.5 * b.mass * b.v.length_squared() + 0.5 * w.dot(b.inertia * w) - b.mass * g.dot(b.x)
            })
            .sum()
    }

    /// The moving bodies' groups in the system.
    pub(crate) fn body_groups(&self) -> usize {
        self.pattern.dims.len() - self.rows.len()
    }

    /// Rope `rope` between its ends, m, unstretched: the free lengths of the spans on its path and the arcs on its
    /// interior rims, each its radius times its wrap (followed for a rim with a sense, `rope/path.rs`; else the angle
    /// between its spans). The rope wound on a drum is not counted.
    #[must_use]
    pub fn rope_length(&self, rope: usize) -> f64 {
        self.ropes.get(rope).map_or(0.0, crate::rope::Rope::length)
    }

    /// The line each rope lies on, round its rims too, for drawing it.
    #[must_use]
    pub fn rope_curves(&self) -> Vec<Vec<DVec3>> {
        self.ropes.iter().map(|r| r.curve(&self.bodies)).collect()
    }

    /// Whether rope `rope` lies on its node `node` (as made: start, rims, end): false for a rim it has left.
    #[must_use]
    pub fn rope_on(&self, rope: usize, node: usize) -> bool {
        self.ropes.get(rope).is_some_and(|r| r.nodes.iter().any(|n| n.design == node))
    }

    /// The tension of rope `rope`'s span `span`, N, its spans counted along its path as it stands (none past a rim it
    /// has left).
    #[must_use]
    pub fn rope_tension(&self, rope: usize, span: usize) -> f64 {
        self.ropes.get(rope).and_then(|r| r.spans.get(span)).map_or(0.0, |s| -s.impulse / self.settings.step)
    }

    /// The free length of rope `rope`'s span `span`, m, its spans counted along its path as it stands.
    #[must_use]
    pub fn rope_free(&self, rope: usize, span: usize) -> f64 {
        self.ropes.get(rope).and_then(|r| r.spans.get(span)).map_or(0.0, |s| s.free)
    }

    /// Work and time so far.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Simulated time, s.
    #[must_use]
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Unknowns in the system, and blocks in its factor.
    #[must_use]
    pub fn size(&self) -> (usize, usize) {
        (self.pattern.unknowns, self.pattern.slots)
    }

    /// Dynamic P5 cargo-merging counts: `(currently merged, total merges, total splits)`.
    #[must_use]
    pub fn cargo_counts(&self) -> (usize, u64, u64) {
        (self.cargo.merged.len(), self.cargo.merges, self.cargo.splits)
    }

    /// Enables or disables dynamic P5 cargo merging (turning it off splits all currently merged cargo).
    pub fn set_cargo(&mut self, enabled: bool) {
        self.settings.cargo = enabled;
        if !enabled {
            self.cargo.clear(&mut self.bodies);
        }
    }

    /// Whether model body `body` is currently asleep.
    #[must_use]
    pub fn is_asleep(&self, body: usize) -> bool {
        self.members.get(body).and_then(|m| self.bodies.get(m.group)).is_some_and(|b| b.asleep)
    }

    /// Enables or disables per-step full 6-DOF joint reaction tracking (`ReactionIndex` / `indexed_loads`).
    pub fn set_track_reactions(&mut self, enabled: bool) {
        self.track_reactions = enabled;
    }

    /// World gravity vector, m/s².
    #[must_use]
    pub fn gravity(&self) -> DVec3 {
        self.settings.gravity
    }

    /// Queues an external world force `force` (N) acting at world `point` (m) on model body `body` for the next step.
    /// On cargo merged onto a carrier it is the carrier's, through the patch the cargo stands on.
    pub fn apply_force(&mut self, body: usize, force: DVec3, point: DVec3) {
        let Some(m) = self.members.get(body) else { return };
        let Some(b) = self.ridden(m.group, force, |x| (point - x).cross(force)) else { return };
        if b.fixed {
            return;
        }
        b.ext_force += force;
        b.ext_torque += (point - b.x).cross(force);
        if b.asleep && force.length_squared() > 0.0 {
            b.asleep = false;
            b.still = 0.0;
        }
    }

    /// Queues an external world moment `moment` (N·m) on model body `body` for the next step.
    pub fn apply_moment(&mut self, body: usize, moment: DVec3) {
        let group = self.members.get(body).map(|m| m.group);
        let b = group.filter(|_| moment != DVec3::ZERO).and_then(|g| self.ridden(g, DVec3::ZERO, |_| moment));
        if let Some(b) = b.filter(|b| !b.fixed) {
            b.ext_torque += moment;
            (b.asleep, b.still) = (false, 0.0);
        }
    }

    /// The body that takes a push on `body`: its carrier for merged cargo, whose patch has the push to hold with it
    /// (`moment` gives the push's moment about a point).
    fn ridden(&mut self, body: usize, force: DVec3, moment: impl Fn(DVec3) -> DVec3) -> Option<&mut Body> {
        let on = self.bodies.get(body)?.merged_into;
        if let Some(at) = on.and_then(|c| self.bodies.get(c)).map(|c| c.x) {
            self.cargo.push(body, force, moment(at));
        }
        self.bodies.get_mut(on.unwrap_or(body))
    }

    /// Updates model body `body`'s mass (kg) and principal inertia (kg·m², in the model body's local axes). For one welded
    /// with others they are the whole weldment's.
    pub fn set_mass(&mut self, body: usize, mass: f64, inertia: DVec3) {
        let Some(&m) = self.members.get(body) else { return };
        let Some(b) = self.bodies.get_mut(m.group) else { return };
        let r = DMat3::from_quat(m.rot);
        b.mass = mass;
        b.inertia = r * DMat3::from_diagonal(inertia) * r.transpose();
        (b.asleep, b.still) = (false, 0.0);
        if b.merged_into.is_some() {
            self.cargo.rebuild_carriers(&mut self.bodies);
        }
    }

    /// What slows model body `body` as it moves, until it is set again: a force `−c (v, ω)` and a moment about its centre, `c` the rows of a
    /// symmetric six by six, world axes, that takes motion from it whichever way it goes (none if it is all nought). It is taken by the speed
    /// the step ends with, so it holds back however strong it is. Not on a body that neither a joint nor a row holds, which is not
    /// in the system.
    pub fn set_drag(&mut self, body: usize, c: [[f64; 6]; 6]) {
        let Some(at) = self.members.get(body).map(|m| m.group) else { return };
        self.drags.retain(|d| d.0 != at);
        if c != [[0.0; 6]; 6] {
            self.drags.push((at, c));
        }
    }

    /// Dynamically adds a loose (unjointed) body to the simulation and returns its model body index.
    pub fn add_body(&mut self, desc: &BodyDesc) -> usize {
        let idx = self.members.len();
        let g = self.bodies.len();
        let body = combine(&[(idx, desc)]);
        self.pairs.add_body(&self.bodies, &body);
        self.bodies.push(body);
        self.members.push(Member { group: g, at: DVec3::ZERO, rot: desc.rotation });
        self.group_of.push(None);
        idx
    }

    /// Builds an adjacency index of active joints, ground contacts, and pair contacts per solver body.
    #[must_use]
    pub fn reaction_index(&self) -> ReactionIndex {
        let n = self.bodies.len();
        let mut joints = vec![Vec::new(); n];
        for (ji, j) in self.joints.iter().enumerate() {
            if let Some(list) = joints.get_mut(j.a) {
                list.push(ji);
            }
            if let Some(list) = joints.get_mut(j.b) {
                list.push(ji);
            }
        }
        let mut ground = vec![Vec::new(); n];
        for (ci, c) in self.contacts.iter().enumerate() {
            if c.state != State::Off
                && let Some(list) = ground.get_mut(c.body)
            {
                list.push(ci);
            }
        }
        let mut pairs = vec![Vec::new(); n];
        for (pi, p) in self.pairs.contacts.iter().enumerate() {
            if p.body_a != usize::MAX
                && let Some(list) = pairs.get_mut(p.body_a)
            {
                list.push(pi);
            }
            if let Some(list) = pairs.get_mut(p.body_b) {
                list.push(pi);
            }
        }
        ReactionIndex { joints, ground, pairs }
    }

    /// Collects all joint and contact reaction loads acting on model body `body` using `index`.
    pub fn indexed_loads(&self, index: &ReactionIndex, body: usize, out: &mut Vec<ReactionLoad>) {
        out.clear();
        let Some(&m) = self.members.get(body) else { return };
        let g = m.group;
        let h = self.settings.step;
        if h <= 0.0 {
            return;
        }
        for &ji in index.joints.get(g).into_iter().flatten() {
            let Some(j) = self.joints.get(ji) else { continue };
            if j.reaction_force == DVec3::ZERO && j.reaction_moment == DVec3::ZERO {
                continue;
            }
            let sign = if j.b == g { 1.0 } else { -1.0 };
            out.push(ReactionLoad {
                at: j.reaction_at,
                force: j.reaction_force * sign,
                moment: j.reaction_moment * sign,
            });
        }
        for &ci in index.ground.get(g).into_iter().flatten() {
            let Some(c) = self.contacts.get(ci) else { continue };
            let force = DVec3::new(c.impulse[1], c.impulse[0], c.impulse[2]) / h;
            if force != DVec3::ZERO {
                out.push(ReactionLoad { at: c.point, force, moment: DVec3::ZERO });
            }
        }
        for &pi in index.pairs.get(g).into_iter().flatten() {
            let Some(p) = self.pairs.contacts.get(pi) else { continue };
            let f_on_b = (p.normal * p.impulse[0] + p.t1 * p.impulse[1] + p.t2 * p.impulse[2]) / h;
            if f_on_b == DVec3::ZERO {
                continue;
            }
            if p.body_b == g {
                out.push(ReactionLoad { at: p.point_b, force: f_on_b, moment: DVec3::ZERO });
            } else {
                out.push(ReactionLoad { at: p.point_a, force: -f_on_b, moment: DVec3::ZERO });
            }
        }
    }
}

/// The model's ropes on the merged bodies.
fn build_ropes(model: &Model, members: &[Member], bodies: &[Body]) -> Vec<Rope> {
    model
        .ropes
        .iter()
        .map(|d| {
            let all: Vec<(bool, Node)> = d
                .nodes
                .iter()
                .enumerate()
                .filter_map(|(design, n)| {
                    let m = members.get(n.body)?;
                    let place = match n.place {
                        crate::model::RopePlace::Point(p) => crate::model::RopePlace::Point(m.at + m.rot * p),
                        crate::model::RopePlace::Rim { centre, axis, radius, slip_friction, sense } => {
                            crate::model::RopePlace::Rim {
                                centre: m.at + m.rot * centre,
                                axis: m.rot * axis,
                                radius,
                                slip_friction,
                                sense,
                            }
                        }
                    };
                    let node = Node { body: m.group, place, slip: 0, ratio: 1.0, t_slack: 0.0, design, wrap: 0.0 };
                    Some((n.off, node))
                })
                .collect();
            // The rims the rope has left are kept aside; the rest are its path.
            let off = all.iter().filter(|(off, _)| *off).map(|&(_, n)| n).collect();
            let nodes = all.iter().filter(|(off, _)| !*off).map(|&(_, n)| n).collect();
            let spans = d
                .free
                .iter()
                .zip(&d.ends)
                .map(|(&free, &(a, b))| Span { free, a, b, group: 0, taut: true, impulse: 0.0 })
                .collect();
            let mut rope = Rope {
                nodes,
                off,
                spans,
                spool: d.spool,
                stiffness: d.stiffness.max(1.0),
                retardation: d.retardation,
                density: d.mass.max(0.0),
            };
            rope.locate(bodies);
            rope.start_wraps(bodies);
            rope
        })
        .collect()
}

/// The upward faces of fixed bodies' boxes.
fn find_surfaces(bodies: &[Body]) -> Vec<Surface> {
    let mut out = Vec::new();
    for b in bodies.iter().filter(|b| b.fixed) {
        for p in &b.pieces {
            let Shape::Box { half_extents: e } = p.shape else { continue };
            let rot = b.q * p.rot;
            let at = b.x + b.q * p.at;
            let axes = [rot * DVec3::X * e.x, rot * DVec3::Y * e.y, rot * DVec3::Z * e.z];
            let ext = |k: usize| axes.iter().map(|a| a.to_array().get(k).copied().unwrap_or(0.0).abs()).sum::<f64>();
            out.push(Surface {
                top: at.y + ext(1),
                min: [at.x - ext(0), at.z - ext(2)],
                max: [at.x + ext(0), at.z + ext(2)],
                friction: p.friction,
            });
        }
    }
    out
}
