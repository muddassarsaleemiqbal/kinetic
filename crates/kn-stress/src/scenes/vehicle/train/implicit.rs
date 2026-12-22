//! The train stepped on `kn_implicit::Solver`: its pull, its weld checks and its edits there.

use std::sync::Arc;
use std::time::Instant;

use kn_implicit::BodyState;
use kn_math::DVec3;
use kn_physics::{BodyLoad, Material, Pose};
use kn_units::Newtons;
use rayon::prelude::*;

use super::super::groups::{mass_of, split};
use super::super::impact::implicit_touches;
use super::check::{Due, Motion, Read, assess};
use super::{COLUMNS, PITCH, PULL, ROWS, Tow, Train, WELD_SIDE, is_lead, real};

/// How a guideway's kerb holds an axle's guide wheels: N/m, N·s/m, and the most, N.
const KERB: (f64, f64, f64) = (6e5, 5e4, 1e5);

/// The load the scene gives body `k` of `mass` kg, a designed wagon's `chassis` or not, at its centre: `pull` on the
/// lead wagon of each of the train's `leads`, or what `tow` gives a driven train; none for a body given none.
fn given(
    (k, mass, chassis): (usize, f64, bool),
    state: &BodyState,
    leads: (usize, usize),
    (pull, tow): (DVec3, Option<Tow>),
) -> Option<BodyLoad> {
    let lead = is_lead(k, leads);
    let Some(tow) = tow else {
        return lead.then_some(BodyLoad { at: state.at, force: pull, moment: DVec3::ZERO });
    };
    let along = tow.each * mass + if lead { tow.lead } else { 0.0 };
    let (across, moment) = if chassis { kerbs(state) } else { (0.0, DVec3::ZERO) };
    Some(BodyLoad { at: state.at, force: DVec3::new(along, 0.0, across), moment })
}

/// The kerbs' push across the way on a wagon's two axles, N, and its moment about the wagon's centre. A train whose
/// wagons each turn about their middles and draw the next by their tails passes a sway down its length undamped, so it
/// cannot be steered by its head: like a guided bus's, each axle is held.
fn kerbs(state: &BodyState) -> (f64, DVec3) {
    let reach = state.turn * DVec3::X * (real(COLUMNS) * PITCH / 2.0 - 0.7);
    [reach, -reach].iter().fold((0.0, DVec3::ZERO), |(force, moment), &arm| {
        let (z, v) = ((state.at + arm).z, (state.velocity + state.spin.cross(arm)).z);
        let push = kn_math::det::clamp(-KERB.0 * z - KERB.1 * v, -KERB.2, KERB.2);
        (force + push, moment + arm.cross(DVec3::Z * push))
    })
}

impl Train {
    /// Re-splits body `b`'s group on `kn_implicit::Solver`, updating its mass and spawning detached pieces as loose
    /// bodies. Returns the milliseconds taken.
    fn resplit_implicit(
        &mut self,
        solver: &mut kn_implicit::Solver,
        shapes: &mut Vec<(kn_physics::Shape, Material)>,
        b: usize,
        now: u64,
    ) -> f64 {
        let started = Instant::now();
        let Some(body) = self.bodies.get(b) else { return 0.0 };
        let (id, implicit_id, origin, chassis) = (body.id, body.implicit_id, body.origin, body.chassis);
        let mut groups = split(&body.group.parts, &self.specs, &self.welds, &self.adjacent).into_iter();
        let Some(main) = groups.next() else { return 0.0 };
        let (pos, rot) = solver.body_pose(implicit_id);
        let pose = Pose::new(pos, rot);
        let (v, w) = solver.body_velocity(implicit_id);
        let mp = mass_of(&main, &self.specs, PITCH);
        let inertia = DVec3::new(mp.inertia[0].value(), mp.inertia[1].value(), mp.inertia[2].value());
        solver.set_mass(implicit_id, mp.mass.value(), inertia);
        let mut rebuilt = self.body(id, main, origin, Some(now), chassis);
        rebuilt.implicit_id = implicit_id;
        if let Some(body) = self.bodies.get_mut(b) {
            *body = rebuilt;
        }
        if groups.len() > 0 {
            self.cut(b, solver);
        }
        for piece in groups {
            let centre = pose.transform_point(piece.centre - origin);
            let r = centre - pose.position;
            let (shape, _) = self.boxed(&piece.parts);
            let mp = mass_of(&piece, &self.specs, PITCH);
            let desc = kn_implicit::BodyDesc {
                mass: mp.mass.value().max(1e-3),
                inertia: DVec3::new(mp.inertia[0].value(), mp.inertia[1].value(), mp.inertia[2].value())
                    .max(DVec3::splat(1e-6)),
                position: centre,
                rotation: pose.rotation,
                velocity: v + w.cross(r),
                angular_velocity: w,
                shape,
                friction: Material::STEEL.friction,
                group: 0,
                fixed: false,
                collides: true,
            };
            let new_idx = solver.add_body(&desc);
            shapes.push((shape, Material::STEEL));
            let at = piece.centre;
            let mut body = self.body(id, piece, at, Some(now), false);
            body.implicit_id = new_idx;
            self.bodies.push(body);
            self.pieces += 1;
        }
        started.elapsed().as_secs_f64() * 1e3
    }

    /// Runs `Train`'s weld checks, 2 s edit, 3 s weld break, and lead pull directly against `kn_implicit::Solver`.
    pub(crate) fn control_implicit(
        &mut self,
        solver: &mut kn_implicit::Solver,
        shapes: &mut Vec<(kn_physics::Shape, Material)>,
        t: f64,
        step: u64,
    ) -> bool {
        self.frames.take_up(step);
        let ramp = DVec3::new(PULL * kn_math::det::min(t / 2.0, 1.0), 0.0, 0.0);
        let pull = if self.tow.is_some() { DVec3::ZERO } else { ramp };
        // Not before the first step, as on the world (`Train::control`).
        if self.framed && step > 0 {
            let past = self.weld_loads_implicit(solver, pull, step);
            self.past.extend(past.into_iter().flat_map(|(_, welds)| welds));
        }
        if self.tow.is_none() && !self.events[0] && t >= 2.0 {
            self.events[0] = true;
            self.edit_implicit(solver, shapes, step);
        }
        if self.tow.is_none() && !self.events[1] && t >= 3.0 {
            self.events[1] = true;
            self.break_implicit(solver, shapes, step);
        }
        for (k, b) in self.bodies.iter().enumerate() {
            let state = solver.body_state(b.implicit_id);
            if let Some(load) = given((k, b.group.mass, b.chassis), &state, self.leads, (pull, self.tow)) {
                solver.apply_force(b.implicit_id, load.force, load.at);
                solver.apply_moment(b.implicit_id, load.moment);
            }
        }
        false
    }

    /// The edit: a part deleted from the first wagon's chassis, its group split again.
    pub(crate) fn edit_implicit(
        &mut self,
        solver: &mut kn_implicit::Solver,
        shapes: &mut Vec<(kn_physics::Shape, Material)>,
        step: u64,
    ) {
        let gone = self.marks.0;
        self.unweld(gone);
        self.gone.push(gone);
        if let Some(b) = self.bodies.first_mut() {
            b.group.parts.retain(|&p| p != gone);
        }
        self.times[1] = self.resplit_implicit(solver, shapes, 0, step);
    }

    /// The break: the welds across the marked wagon's end part, and its last four columns come away.
    pub(crate) fn break_implicit(
        &mut self,
        solver: &mut kn_implicit::Solver,
        shapes: &mut Vec<(kn_physics::Shape, Material)>,
        step: u64,
    ) {
        let mut hit = std::collections::BTreeSet::new();
        let first = self.marks.1;
        for r in 0..ROWS {
            let part = first + (COLUMNS - 4) * ROWS + r;
            let across = self.adjacent.get(part).into_iter().flatten().copied().collect::<Vec<_>>();
            for wi in across {
                if let Some(w) = Arc::make_mut(&mut self.welds).get_mut(wi)
                    && w.b == part
                    && w.a + ROWS == part
                {
                    w.broken = true;
                    self.broken += 1;
                    hit.insert(w.a);
                }
            }
        }
        let touched: Vec<usize> = (0..self.bodies.len())
            .filter(|&b| self.bodies.get(b).is_some_and(|body| body.group.parts.iter().any(|p| hit.contains(p))))
            .collect();
        for b in touched {
            let ms = self.resplit_implicit(solver, shapes, b, step);
            self.times[2] = kn_math::det::max(self.times[2], ms);
        }
    }

    /// Weld load checks backed by `kn_implicit::Solver`'s reaction index.
    fn weld_loads_implicit(
        &mut self,
        solver: &kn_implicit::Solver,
        pull: DVec3,
        step: u64,
    ) -> Vec<(usize, Vec<usize>)> {
        let started = Instant::now();
        let g = solver.gravity();
        let (frames, leads, h, tow) = (&self.frames, self.leads, self.step, self.tow);
        let side = kn_units::Meters::new(WELD_SIDE);
        let section = kn_physics::Section::Rectangle { y: side, z: side };
        let index = solver.reaction_index();
        let due: Vec<(usize, Newtons, Due)> = self
            .bodies
            .par_iter_mut()
            .enumerate()
            .map_init(
                || (Vec::new(), Vec::new(), Vec::new(), kn_structure::Scratch::default()),
                |(raw, read, touched, scratch), (k, b)| {
                    let f = b.frame?;
                    if solver.is_asleep(b.implicit_id) {
                        b.motion = Motion::default();
                        return None;
                    }
                    let (pos, rot) = solver.body_pose(b.implicit_id);
                    let pose = Pose::new(pos, rot);
                    let (_, omega) = solver.body_velocity(b.implicit_id);
                    solver.indexed_loads(&index, b.implicit_id, raw);
                    read.clear();
                    read.extend(raw.iter().map(|l| BodyLoad { at: l.at, force: l.force, moment: l.moment }));
                    let touches = implicit_touches(solver, &index, b.implicit_id, touched);
                    let pulled =
                        given((k, b.group.mass, b.chassis), &solver.body_state(b.implicit_id), leads, (pull, tow));
                    let held = read.len().saturating_sub(touches.len());
                    let body = Read { pose, read, held, touches: &touches, pulled, omega, g };
                    let (peak, due) = assess((frames, f), &mut b.motion, &body, (&b.watch, step, h), scratch)?;
                    Some((k, peak, due))
                },
            )
            .flatten()
            .collect();
        self.finish_weld_loads(due, section, step, started)
    }
}
