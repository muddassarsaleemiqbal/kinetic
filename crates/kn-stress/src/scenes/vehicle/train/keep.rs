//! What the level of detail asks of the train (`docs/design/lod.md` §2, `lod-mechanical.md` §2): its welds' frames
//! built off the simulation's thread and dropped again, the little of it that is kept while it is far and the train
//! laid again from that, and its whole state for a save.

use std::sync::Arc;

use kn_implicit::{BodyState, Solver};
use kn_math::DVec3;
use kn_physics::{Material, Shape};
use kn_structure::{Response, Watch};
use kn_units::Seconds;

use super::super::groups::{Frames, Group, PartSpec, Weld, mass_of, split};
use super::check::Motion;
use super::{COLUMNS, PER_WAGON, PITCH, ROWS, Tow, Train, framed, real};
use crate::rig::cuboid;

/// The frames of a train's bodies built apart from it: the frames, and each body's own with its beams' welds.
pub(crate) struct Framework {
    frames: Frames,
    of: Vec<(Option<usize>, Vec<usize>)>,
}

/// What a train is while it is far: the welds broken in it and the parts gone from it (the rest is its design), and
/// where its bodies stood about its lead wagon.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Parked {
    broken: Vec<usize>,
    gone: Vec<usize>,
    pub(super) bodies: Vec<BodyState>,
    /// How many of the welds broke under it, not cut by an edit.
    torn: usize,
}

impl Parked {
    /// Its size, bytes.
    pub(crate) fn bytes(&self) -> usize {
        size_of_val(self.broken.as_slice()) + size_of_val(self.gone.as_slice()) + size_of_val(self.bodies.as_slice())
    }
}

/// A piece left behind: its box, its mass and where it lay.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Left {
    pub(crate) shape: Shape,
    pub(crate) mass: f64,
    pub(crate) state: BodyState,
}

/// One body in a save.
#[derive(serde::Serialize, serde::Deserialize)]
struct LiveBody {
    implicit_id: usize,
    /// Its group's first part, which names the group.
    first: usize,
    origin: DVec3,
    chassis: bool,
    watch: Watch,
    worst: f64,
    /// Its modes' response, if it is its present frame's.
    response: Option<Response>,
    /// The step its frame is taken up at, if it is still being built.
    due: Option<u64>,
}

/// A train's whole state beside its solver's, for a save.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Live {
    broken: Vec<usize>,
    gone: Vec<usize>,
    bodies: Vec<LiveBody>,
    framed: bool,
    tow: Option<Tow>,
    step: Seconds,
    events: [bool; 2],
    past: Vec<usize>,
    tallies: (usize, f64, f64, usize, u64, [u64; 3]),
}

impl Train {
    /// Drives the train by `tow` instead of scene I's pull, edit and break.
    pub(crate) const fn set_tow(&mut self, tow: Tow) {
        self.tow = Some(tow);
    }

    /// The step its bodies' elastic modes are stepped by.
    pub(crate) const fn set_step(&mut self, step: Seconds) {
        self.step = step;
    }

    /// Its mass, kg.
    pub(crate) fn mass(&self) -> f64 {
        self.bodies.iter().map(|b| b.group.mass).sum()
    }

    /// Each row's lead wagon's body in the solver.
    pub(crate) fn lead(&self) -> usize {
        self.bodies.first().map_or(0, |b| b.implicit_id)
    }

    /// Its wagons' chassis in the solver, the lead first.
    pub(crate) fn chassis(&self) -> impl Iterator<Item = usize> + '_ {
        self.bodies.iter().filter(|b| b.chassis).map(|b| b.implicit_id)
    }

    /// Its wagons' bodies in the solver, and whether each is a wheel; not the pieces that came away.
    pub(crate) fn rolling(&self) -> impl Iterator<Item = (usize, bool)> + '_ {
        let designed = self.leads.0 * self.leads.1 * PER_WAGON;
        self.bodies.iter().take(designed).enumerate().map(|(k, b)| (b.implicit_id, k % PER_WAGON != 0))
    }

    /// Its worst weld at the last checks, a share of steel's ultimate strength; the welds broken, the pieces that came
    /// away and are with it, and the checks made.
    pub(crate) const fn tally(&self) -> (f64, usize, usize, u64) {
        (self.worst, self.broken, self.pieces, self.checks.1)
    }

    /// Breaks every weld of part `part`.
    pub(super) fn unweld(&mut self, part: usize) {
        let welds = Arc::make_mut(&mut self.welds);
        for &wi in self.adjacent.get(part).into_iter().flatten() {
            if let Some(w) = welds.get_mut(wi) {
                w.broken = true;
            }
        }
    }

    /// Cuts the box that chassis `b` collides by down to the parts it still has, once some along its edge are gone: a
    /// piece that came away started inside the whole one, and was thrown out of it.
    pub(super) fn cut(&self, b: usize, solver: &mut Solver) {
        let Some(b) = self.bodies.get(b).filter(|b| b.chassis) else { return };
        let (shape, centre) = self.boxed(&b.group.parts);
        let whole = cuboid(real(COLUMNS) * PITCH, PITCH, real(ROWS) * PITCH);
        let half = |s| if let Shape::Box { half_extents } = s { half_extents } else { DVec3::ZERO };
        if (half(whole) - half(shape)).length() > 0.25 * PITCH {
            solver.set_shape(b.implicit_id, shape, centre - b.origin);
        }
    }

    /// The box round `parts`, along the parts' frame's axes, and its centre there.
    pub(super) fn boxed(&self, parts: &[usize]) -> (Shape, DVec3) {
        let none = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        let (lo, hi) = parts
            .iter()
            .filter_map(|&p| self.specs.get(p))
            .fold(none, |(lo, hi), s: &PartSpec| (lo.min(s.at), hi.max(s.at)));
        let size = (hi - lo) + DVec3::splat(PITCH);
        (cuboid(size.x, size.y, size.z), (lo + hi) / 2.0)
    }

    /// The build of every body's frame, to run on another thread: it shares the train's parts and welds as they are.
    pub(crate) fn framework(&self) -> impl FnOnce() -> Framework + Send + use<> {
        let (specs, welds, adjacent) = (self.specs.clone(), self.welds.clone(), self.adjacent.clone());
        let bodies: Vec<(Group, DVec3, bool)> =
            self.bodies.iter().map(|b| (b.group.clone(), b.origin, b.chassis)).collect();
        move || {
            let mut frames = Frames::default();
            let mut local = vec![usize::MAX; specs.len()];
            let tables = (specs.as_slice(), welds.as_slice(), adjacent.as_slice());
            let of = bodies
                .iter()
                .map(|(group, origin, chassis)| {
                    framed(&mut frames, tables, &mut local, (group, *origin, *chassis), None)
                })
                .collect();
            Framework { frames, of }
        }
    }

    /// Takes a [`Train::framework`] built from it as it stands: its welds are checked from the next step on, each
    /// body's motion starting at rest under its loads.
    pub(crate) fn take_framework(&mut self, built: Framework) {
        for (b, (frame, welds)) in self.bodies.iter_mut().zip(built.of) {
            (b.frame, b.welds) = (frame, welds);
            (b.watch, b.motion) = (Watch::default(), Motion::default());
        }
        self.frames = built.frames;
        self.framed = true;
    }

    /// Gives up its frames, for the caller to drop where it does not matter how long that takes.
    pub(crate) fn drop_framework(&mut self) -> impl Send + use<> {
        self.framed = false;
        let mut of = Vec::with_capacity(self.bodies.len());
        for b in &mut self.bodies {
            b.frame = None;
            b.motion = Motion::default();
            of.push(core::mem::take(&mut b.welds));
        }
        (core::mem::take(&mut self.frames), of)
    }

    /// The indices of the welds broken.
    fn broken_welds(&self) -> Vec<usize> {
        self.welds.iter().enumerate().filter(|(_, w)| w.broken).map(|(i, _)| i).collect()
    }

    /// What is kept of it while it is far: its breaks and edits and its bodies' states about its lead wagon's place
    /// along its road; and the pieces that came away, which stay where they lie.
    pub(crate) fn park(&self, solver: &Solver) -> (Parked, Vec<Left>) {
        let about = DVec3::X * solver.body_pose(self.lead()).0.x;
        let designed = self.leads.0 * self.leads.1 * PER_WAGON;
        let mut gone = self.gone.clone();
        let mut left = Vec::new();
        for b in self.bodies.iter().skip(designed) {
            gone.extend(&b.group.parts);
            let state = solver.body_state(b.implicit_id);
            left.push(Left { shape: self.boxed(&b.group.parts).0, mass: b.group.mass, state });
        }
        let state = |b: &super::Body| {
            let s = solver.body_state(b.implicit_id);
            BodyState { at: s.at - about, ..s }
        };
        let bodies = self.bodies.iter().take(designed).map(state).collect();
        (Parked { broken: self.broken_welds(), gone, bodies, torn: self.broken }, left)
    }

    /// Makes a train freshly laid the one `parked` tells of: its welds broken, its parts gone, and its bodies' masses
    /// and states in `solver`.
    pub(crate) fn unpark(&mut self, solver: &mut Solver, parked: Parked) {
        let groups = self.regroup(&parked.broken, &parked.gone);
        (self.gone, self.broken) = (parked.gone, parked.torn);
        for (k, state) in parked.bodies.into_iter().enumerate() {
            let Some(b) = self.bodies.get_mut(k) else { continue };
            let first = |p: &usize| groups.binary_search_by_key(&Some(*p), |g| g.parts.first().copied()).ok();
            let kept = b.group.parts.iter().find_map(first).and_then(|i| groups.get(i));
            solver.set_body_states([(b.implicit_id, state)]);
            if let Some(g) = kept.filter(|g| g.parts.len() != b.group.parts.len()) {
                b.group = g.clone();
                let m = mass_of(g, &self.specs, PITCH);
                solver.set_mass(b.implicit_id, m.mass.value(), DVec3::from_array(m.inertia.map(|i| i.value())));
                self.cut(k, solver);
            }
        }
    }

    /// Its groups with only `broken` welds broken and the parts `gone` out of it.
    fn regroup(&mut self, broken: &[usize], gone: &[usize]) -> Vec<Group> {
        let welds: &mut Vec<Weld> = Arc::make_mut(&mut self.welds);
        for w in welds.iter_mut() {
            w.broken = false;
        }
        for &i in broken {
            if let Some(w) = welds.get_mut(i) {
                w.broken = true;
            }
        }
        let mut out: Vec<usize> = gone.to_vec();
        out.sort_unstable();
        let parts: Vec<usize> = (0..self.specs.len()).filter(|p| out.binary_search(p).is_err()).collect();
        split(&parts, &self.specs, &self.welds, &self.adjacent)
    }

    /// Its whole state beside its solver's.
    pub(crate) fn live(&self) -> Live {
        let bodies = self.bodies.iter().map(|b| LiveBody {
            implicit_id: b.implicit_id,
            first: b.group.parts.first().copied().unwrap_or(usize::MAX),
            origin: b.origin,
            chassis: b.chassis,
            watch: b.watch,
            worst: b.worst,
            response: b.frame.and_then(|f| b.motion.on(f)),
            due: b.frame.and_then(|f| self.frames.due(f)),
        });
        Live {
            bodies: bodies.collect(),
            broken: self.broken_welds(),
            gone: self.gone.clone(),
            framed: self.framed,
            tow: self.tow,
            step: self.step,
            events: self.events,
            past: self.past.iter().copied().collect(),
            tallies: (self.broken, self.most, self.worst, self.pieces, self.checks.1, self.by),
        }
    }

    /// Goes back to `live`, a save of a train of its design, and gives the shapes of the pieces that had come away.
    pub(crate) fn set_live(&mut self, live: Live) -> Vec<(Shape, Material)> {
        let groups = self.regroup(&live.broken, &live.gone);
        let designed = self.leads.0 * self.leads.1 * PER_WAGON;
        self.framed = live.framed;
        self.frames = Frames::default();
        let id = self.bodies.first().map(|b| b.id);
        let (mut bodies, mut shapes) = (Vec::with_capacity(live.bodies.len()), Vec::new());
        for (k, b) in live.bodies.into_iter().enumerate() {
            let at = groups.binary_search_by_key(&Some(b.first), |g| g.parts.first().copied());
            let Some(group) = at.ok().and_then(|i| groups.get(i)).cloned() else { continue };
            let Some(id) = self.bodies.get(k).map(|b| b.id).or(id) else { continue };
            if k >= designed {
                shapes.push((self.boxed(&group.parts).0, Material::STEEL));
            }
            let mut body = self.body(id, group, b.origin, b.due.map(|d| d.saturating_sub(1)), b.chassis);
            body.implicit_id = b.implicit_id;
            (body.watch, body.worst) = (b.watch, b.worst);
            if let (Some(f), Some(response)) = (body.frame, b.response) {
                body.motion = Motion::resuming(f, response);
            }
            bodies.push(body);
        }
        self.bodies = bodies;
        (self.gone, self.tow, self.step, self.events) = (live.gone, live.tow, live.step, live.events);
        self.past = live.past.into_iter().collect();
        (self.broken, self.most, self.worst, self.pieces, self.checks.1, self.by) = live.tallies;
        shapes
    }
}
