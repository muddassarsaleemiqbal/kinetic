//! External rows in the solve (`kn_articulation::ExternalEntry`, `consistency.md` §2): rows the world's users put to
//! the solver beside its own, each one scalar `J v` on a body's force and moment or a joint's coordinates, solved
//! with the joint rows block by block and exactly (`block.rs`).
//!
//! Each kind is a row of the same three terms as the solver's own (`Terms`: the residual `r`, the impulse's bounds and
//! a compliance):
//!
//! - **Bounded**: `J v = rate` while `|λ| ≤ h max(0, cap + slope |J v|)`, as a joint's dry friction (`Kind::Bounded`),
//!   its cap read at the iterate (Coulomb friction with a velocity-dependent coefficient, the Stribeck curve's
//!   linear part: Armstrong-Hélouvry, Dupont and Canudas de Wit, "A survey of models, analysis tools and compensation
//!   methods for the control of machines with friction", Automatica 30 (7), 1994).
//! - **OneWay**: `λ ≥ 0`, `J v ≥ rate`, on the rate alone (a sprag clutch: Shigley's *Mechanical Engineering
//!   Design*, 10th ed. 2015, chapter 16, on clutches).
//! - **Resist**: `0 ≤ λ ≤ h cap`, `J v ≥ rate` while within the cap (OneWay's row bounded: a tool's plastic cutting
//!   resistance, Reece's `P_max` held as an impulse bound, `terrain.md` §6.2, as a joint's dry friction is).
//! - **Unilateral**: `λ ≥ 0`, `J v ≥ −gap / h` (a speculative contact: Catto, "Solver2D", 2024), an overlap pushed out
//!   while biased at no more than the contacts' `MAX_PUSH`.
//! - **Compliant**: an implicit spring-damper, its force read at the substep's end, `F = −k C₁ − c u₁` (its damper by
//!   the mean rate where it moves the positions), as a soft constraint (constraint force mixing and error reduction:
//!   Erleben, "Stable, robust and versatile multibody dynamics animation", PhD thesis, Copenhagen 2005, chapter 6;
//!   Catto, "Soft constraints", GDC 2011), and its position moved as the free motion moves the bodies under a steady
//!   force, by the mean of the start and end rates, `C₁ = C₀ + h (u₀ + u₁) / 2` (Newmark's family with `β = 1/2`, `γ =
//!   1`: N. M. Newmark, "A method of computation for structural dynamics", Journal of the Engineering Mechanics
//!   Division 85 (3), 1959; unconditionally stable). The biased pass moves the positions with half the substep's
//!   impulse, the relaxing pass gives the rest (`At`), so a cube on a spring under gravity rests at `m g / k`, still.
//!   With `k` 0, `λ = −h c u₁`, a damper's force on the rate it leaves. Bounded to `[h least, h most]`. Reading the
//!   force at the end damps a mode of frequency `ω` by `ω h / 4` of critical (Hughes, *The Finite Element Method*,
//!   1987, §9.1); a row that asks for it (`ExternalEntry::mean`) reads its mean over the substep instead, which damps
//!   nothing (`averaged`).
//! - **Crush**: one-sided as Unilateral, capped at `h cap` while the overlap is within the stroke: a crush zone
//!   folding at its plateau force (Gibson and Ashby, "Cellular Solids", 2nd ed. 1997, §5.3: a honeycomb's or foam's
//!   plateau stress, flat until densification). What it has crushed stays crushed: within the stroke the row pushes
//!   nothing back out, and once it bottoms out it is rigid at the stroke's end, met as a speculative contact.
//!
//! - **Series**: a tangential contact's carcass spring and damper in series with its tread's damper, bounded, and
//!   two of them sharing one friction ellipse (`series.rs`).
//!
//! **A side that moves by its end rate.** The halves above are the trapezoid rule's: the free motion moves a tree by the
//! mean of its rates, so a steady force that the biased pass gave whole would move it twice as far as it should. A tree
//! that a compliant coupling or a stiff drive line acts on moves by its end rate instead (`substep.rs`,
//! `Scene::mark_by_end_rate`), and there the biased pass must give the whole impulse, backward Euler's, or the row's
//! force is missing from half the travel: a sprocket turned by its motor's oil against its track read 1.62 rad/s, and
//! turned at 1.87 ([`Scene::moves_whole`]).
//!
//! A rate (Bounded's, OneWay's, a damper's) is the row's true rate while biased, `J v` and the free motion's travel
//! beyond `h J v`, which is what moves the positions (a body held still under gravity reads still), and `J v` alone
//! while relaxing, the velocity kept.

mod line;
mod spring;

use crate::Scene;
use crate::block::Terms;
use crate::held::persisted;
use crate::lone::STILL;
use crate::part::Part;
use crate::rows::{Kind, NO_FAST, Owner, Row, Side};
use crate::solve::MAX_PUSH;
use crate::view::View;
use kn_articulation::{ExternalKind, ExternalSide, JointPlace, JointPos, Parent};
use kn_body::Pose;
pub(crate) use spring::{STIFF, is_past, is_stiff};
use spring::{averaged, damped_at, moved_on, ringing, spring_force};

impl Scene<'_> {
    /// External row `ei`'s row, its kept impulse rescaled to this substep.
    pub(crate) fn external_rows(&self, ei: usize, rows: &mut Vec<Row>) {
        let Some(e) = self.externals.get(ei) else { return };
        let h = self.substep();
        let sides = self.external_sides(ei);
        if sides.iter().all(|s| *s == Side::Still) {
            return;
        }
        let c = base(e.kind) + e.moved;
        let lambda = if e.lambda_step > 0.0 { e.lambda * h / e.lambda_step } else { 0.0 };
        let held = self.held_external(ei, &sides, h);
        // Held at its cap over the last substep (`store_external`), or new, with no substep yet to say; one that the free
        // motion held has moved the positions already.
        let whole = self.moves_whole(&sides);
        let saturated = !whole
            && held == 0.0
            && matches!(e.kind, ExternalKind::Bounded { .. } | ExternalKind::Resist { .. })
            && (e.lambda_step <= 0.0 || e.saturated);
        let mut row = Row {
            sides,
            kind: Kind::External {
                kind: e.kind,
                start: c,
                was: 0.0,
                curve: 0.0,
                end: None,
                spring: None,
                gives: 0.0,
                turns: false,
                saturated,
                mean: e.mean,
                whole,
                partner: e.partner,
                coulomb: e.coulomb,
                hold: false,
                stuck: false,
            },
            owner: Owner::External(ei),
            c,
            mass: 0.0,
            share: 1.0,
            fast: NO_FAST,
            lambda,
            held,
        };
        let (travel, was, bend) = self.free_motion(&row, h);
        // Its position is kept from the substep's start, but a row on a tree that holds forces is built where that
        // tree's free motion has already taken it (`drift.rs`), so its sides' free travel is added; the drift then
        // takes it to `c + h J v` at the substep's end. A row on lone bodies alone is built at the substep's start, and
        // gets no drift from `add_drift`, which adds it only to rows on a tree that holds forces; but a lone body
        // handed to this solver moves by its free motion's drift (`lone/state.rs`) all the same, and the row must read
        // it.
        if crate::rows::row_trees(&row).into_iter().flatten().any(|t| self.holds(t)) {
            row.c += travel;
        } else {
            row.c += self.row_drift(&row, h);
        }
        if let Kind::External { was: w, curve, .. } = &mut row.kind {
            *w = was;
            // A side that moves by its end rate travels just what that rate says.
            *curve = if whole { 0.0 } else { bend };
        }
        rows.push(row);
    }

    /// Whether everything a row moves is on trees that this substep moves by their end rates
    /// (`Scene::mark_by_end_rate`): its impulse then moves them whole. Where one side does and another moves by its
    /// mean rate, no share suits both, and the row keeps the halves.
    fn moves_whole(&self, sides: &[Side; 3]) -> bool {
        let ends = |tree: &usize| self.lone.end_trees.binary_search(tree).is_ok();
        !self.lone.end_trees.is_empty()
            && sides.iter().all(|s| match s {
                Side::Still => true,
                Side::Body { tree, .. } | Side::Dof { tree, .. } => ends(tree),
            })
    }

    /// A row's free motion this substep: how far its sides on trees that hold forces moved along it (the first), its
    /// rate at the substep's start that, with its free rate, averages to that travel (the second), and how far that
    /// travel went beyond the trapezoid on its true rates at the start and the free motion's end, the free motion's
    /// curvature (the third). A joint's travel is its change in coordinate from the substep's start, exact for a hinge
    /// or a slider; a body's is read from its link's poses at the substep's start and the free motion's end
    /// (`body_travel`); a ball joint's travel is by its free rate, with no curvature. A lone body's travel is its drift
    /// instead, added apart (`external_rows`), and its start rate its velocity then.
    ///
    /// The curvature is the free motion's own: its joints' springs and dampers push it along a path the solve then
    /// takes it off, and it moves the positions without ever being a rate (`Tree::integrate_positions`). A series row
    /// whose tread slides reads it into its carcass; one whose tread holds is carried by its travel (`series::carry`).
    pub(crate) fn free_motion(&self, row: &Row, h: f64) -> (f64, f64, f64) {
        let link = |tree: usize, link: usize| self.trees.get(tree).and_then(|t| t.links.get(link));
        let rate = if h > 0.0 { 1.0 / h } else { 0.0 };
        row.sides.iter().fold((0.0, 0.0, 0.0), |(travel, was, curve), s| {
            let (dx, u, bend) = match *s {
                Side::Body { tree, link: l, j, .. } if self.holds(tree) => {
                    link(tree, l).map_or((0.0, 0.0, 0.0), |k| body_travel(k, j, h))
                }
                Side::Body { tree, j, .. } => (
                    0.0,
                    self.lone
                        .index
                        .get(tree)
                        .filter(|&&i| i != STILL)
                        .and_then(|&i| self.lone.body_start(i))
                        .map_or(0.0, |v| v.dot(j)),
                    0.0,
                ),
                Side::Dof { tree, link: l, j } if self.holds(tree) => link(tree, l).map_or((0.0, 0.0, 0.0), |k| {
                    let free = k.rk.qd_free.dot(j);
                    match (k.q, k.rk.start) {
                        (JointPos::Angle(q), Some(JointPos::Angle(s)))
                        | (JointPos::Travel(q), Some(JointPos::Travel(s))) => {
                            let dq = (q - s) * j.x;
                            (dq, 2.0 * dq * rate - free, dq - 0.5 * h * (k.rk.qd_start.dot(j) + free))
                        }
                        _ => (h * free, free, 0.0),
                    }
                }),
                Side::Dof { .. } | Side::Still => (0.0, 0.0, 0.0),
            };
            (travel + dx, was + u, curve + bend)
        })
    }

    /// External row `ei`'s sides as built this substep (`external_rows`), all still if it is gone.
    pub(crate) fn external_sides(&self, ei: usize) -> [Side; 3] {
        let mut sides = [Side::Still; 3];
        if let Some(e) = self.externals.get(ei) {
            for (slot, side) in sides.iter_mut().zip(self.sides_now(e)) {
                if let Some(side) = side {
                    *slot = self.halfway_side(e, &side).unwrap_or_else(|| self.external_side(&side));
                }
            }
        }
        sides
    }

    /// The impulse external row `ei` on `sides` holds through the free motion of a substep `h` (`held.rs`), as a
    /// joint's stop holds its own: its kept impulse, within what its kind now allows, for a rigid row on joints'
    /// coordinates alone (see [`Scene::on_coordinates`]); none for any other. Its row starts its solve from it, the
    /// free motion having applied it (`Row::held`).
    ///
    /// Unheld, a stop on a shaft in a ratio coupling held its load on alternate steps only (issue #114, decisions §207):
    /// the coupling's impulse is held, so the free motion pushed the shaft into the stop with the coupling's whole load
    /// and nothing against it, and the solve's correction of that push moved the shaft by its free motion's curvature
    /// the other way (`h (q̇ − q̇_free)`, `Tree::integrate_positions`): 0.47 rad off the stop in one step on a 27:1 pair,
    /// where only the coupling's projection put it back, into the stop.
    ///
    /// A spring holds its last force too, where it may ([`Scene::carry_externals`]), and its row then solves what has
    /// changed of it: with a force the same through the substep that comes to the same thing, and the joint is not flung
    /// about in between. Unheld, a 1.6 kg arm on a spring that beat at 108 radians a step, geared to a slide, was turned
    /// 1.2 rad by the gear's held push alone in every free motion, and its rows were solved for where that had put it
    /// (decisions §865). A crush zone and a row held at its cap are not held: their impulses are split between the
    /// passes by their integration (`external_terms`). A row on bodies that carries on with their loops is held whole
    /// (`held/shoves.rs`).
    pub(crate) fn held_external(&self, ei: usize, sides: &[Side; 3], h: f64) -> f64 {
        let Some(e) = self.externals.get(ei) else { return 0.0 };
        if e.lambda_step <= 0.0 || h <= 0.0 {
            return 0.0;
        }
        let kept = e.lambda * h / e.lambda_step;
        if e.carried && sides.iter().any(|s| matches!(s, Side::Body { .. })) {
            let held = kept * (1.0 - e.let_go);
            return if held.is_finite() { held } else { 0.0 };
        }
        if e.saturated || !self.on_coordinates(sides) {
            return 0.0;
        }
        let (lo, hi) = match e.kind {
            ExternalKind::Bounded { cap, slope, .. } => {
                let most = h * kn_math::det::max(cap + slope * e.rate.abs(), 0.0);
                (-most, most)
            }
            ExternalKind::OneWay { .. } | ExternalKind::Unilateral { .. } => (0.0, f64::INFINITY),
            ExternalKind::Resist { cap, .. } => (0.0, h * kn_math::det::max(cap, 0.0)),
            ExternalKind::Compliant { .. } if !e.carried => return 0.0,
            ExternalKind::Compliant { least, most, .. } => (h * least, h * most),
            ExternalKind::Crush { .. } | ExternalKind::Series { .. } => return 0.0,
        };
        let held = kn_math::det::clamp(kept, lo, hi) * (1.0 - e.let_go);
        if held.is_finite() { held } else { 0.0 }
    }

    /// Says which compliant rows hold their force through the free motion: those on joints' coordinates whose trees
    /// hang from the world by a joint and bear on nothing else outside but through joints, whose forces the free motion
    /// has. A contact's push, a rope's and a row's on a body itself (a tyre's) are not in it. A muscle's held alone
    /// drove a standing foot into the floor in every free motion, for the floor to push back after, and a walker fell
    /// within three seconds (decisions §865). One on a joint that a gear turns holds its force wherever its tree
    /// stands: the gear's push is held, and flung such a joint off alone.
    pub(crate) fn carry_externals(&mut self) {
        let soft = |e: &kn_articulation::ExternalEntry| matches!(e.kind, ExternalKind::Compliant { .. });
        self.carry_shoves();
        if !self.externals.iter().any(soft) {
            return;
        }
        let geared: std::collections::BTreeSet<usize> =
            self.couplings.iter().flat_map(|c| c.terms.iter().map(|t| t.0)).collect();
        let hangs = |t: &kn_articulation::Tree| t.links.first().is_some_and(|l| matches!(l.parent, Parent::World(_)));
        let mut bears: Vec<bool> = self.trees.iter().map(|t| !hangs(t)).collect();
        let mut mark = |body: usize| {
            if let Some(kn_body::Place::Link { tree, .. }) = self.bodies.get(body).map(|b| b.place)
                && let Some(b) = bears.get_mut(tree)
            {
                *b = true;
            }
        };
        for pair in self.contacts.pairs().iter().filter(|p| !self.contacts.points_of(p).is_empty()) {
            mark(pair.a);
            mark(pair.b);
        }
        for node in self.ropes.iter().flat_map(|r| &r.nodes) {
            mark(node.body);
        }
        for side in self.externals.iter().flat_map(|e| e.sides.iter().flatten()) {
            if let ExternalSide::Body { body, .. } = *side {
                mark(body);
            }
        }
        for e in self.externals.iter_mut().filter(|e| soft(e) && !e.carried) {
            e.carried = e.sides.iter().flatten().all(|s| match *s {
                ExternalSide::Body { .. } => false,
                ExternalSide::Dof { joint, .. } => match self.joints.get(joint).map(|j| j.place) {
                    Some(JointPlace::Tree { tree, .. }) => {
                        !bears.get(tree).copied().unwrap_or(true) || geared.contains(&joint)
                    }
                    _ => false,
                },
            });
        }
    }

    /// Whether a row's sides are joints' coordinates alone, on trees that hold forces (at least one): a row whose
    /// travel its joints' coordinates give (`View::coordinate_travel`) and whose force the free motion can hold.
    pub(crate) fn on_coordinates(&self, sides: &[Side; 3]) -> bool {
        sides.iter().all(|s| match *s {
            Side::Still => true,
            Side::Dof { tree, .. } => self.holds(tree),
            Side::Body { .. } => false,
        }) && sides.iter().any(|s| matches!(s, Side::Dof { .. }))
    }

    /// A side of an external row: a body's (its point placed where the body is now) or a joint's coordinates.
    fn external_side(&self, side: &ExternalSide) -> Side {
        match *side {
            ExternalSide::Body { body, force, local, moment } => {
                let pose = crate::pose_of(self.bodies, self.statics, self.trees, body);
                self.body_side(body, force, pose.transform_point(local), moment)
            }
            ExternalSide::Dof { joint, j } => match self.joints.get(joint).map(|e| e.place) {
                Some(JointPlace::Tree { tree, link }) if self.trees.get(tree).is_some_and(|t| !t.asleep) => {
                    Side::Dof { tree, link, j }
                }
                _ => Side::Still,
            },
        }
    }

    /// Keeps an external row's impulse, its force and its rate, `J v` at the velocities kept (`store_impulses`).
    pub(crate) fn store_external(&mut self, ei: usize, row: &Row, h: f64, looped: bool) {
        let rate = self.external_rate(row, None);
        // A Coulomb row's cap is its normal's push (`block/coulomb.rs`), as its normal's impulse stands kept.
        let coulomb = self.externals.get(ei).and_then(|e| e.coulomb).map(|c| {
            let push = self
                .externals
                .get(c.normal)
                .map_or(0.0, |n| if n.lambda_step > 0.0 { n.lambda * h / n.lambda_step } else { 0.0 });
            h * c.cohesion + c.mu * kn_math::det::max(push, 0.0)
        });
        if let Some(e) = self.externals.get_mut(ei) {
            let was = if e.lambda_step > 0.0 { e.lambda * h / e.lambda_step } else { 0.0 };
            e.let_go = if looped { 1.0 - persisted(row.lambda * was, row.lambda * row.lambda) } else { 0.0 };
            e.stiff = is_stiff(&row.kind, h);
            e.lambda = row.lambda;
            e.lambda_step = h;
            e.load = if h > 0.0 { row.lambda / h } else { 0.0 };
            e.rate = rate;
            // At its cap, to the rounding of the impulses: the cap it was solved with, before the next substep's kind
            // may move it (a cutter's bank deepening as it cuts).
            let most = match e.kind {
                ExternalKind::Bounded { slope: 0.0, .. } if coulomb.is_some() => coulomb.unwrap_or(0.0),
                ExternalKind::Bounded { cap, slope: 0.0, .. } => h * cap,
                ExternalKind::Resist { cap, .. } => h * cap,
                _ => 0.0,
            };
            e.saturated = most > 0.0 && row.lambda.abs() >= most * (1.0 - 1e-9);
        }
    }

    /// Moves each external row's gap or position on to where the substep leaves it, `c + h J v` at the velocities the
    /// positions are about to be moved with (after the biased pass), with the free motion's drift in `c` (`drift.rs`),
    /// so it follows its sides as the joints' coordinates do. Read from `h J v` alone, a free body's spring missed the
    /// free motion's own travel and held a 62.8 kg cube 16 mm short of its `m g / k`.
    /// The row keeps that end for the relaxing pass. Each series row's carcass is carried on with it (`series::carry`).
    ///
    /// A rigid row on joints' coordinates alone that bound its sides here is held there by the projection too
    /// (`holds_in_projection`).
    pub(crate) fn move_externals(&mut self, rows: &mut [Vec<Row>], h: f64) {
        let mut carried = Vec::new();
        for row in rows.iter_mut().flatten() {
            if let Owner::External(ei) = row.owner {
                let rate = self.external_rate(row, Some(h));
                let on_coordinates = self.coordinate_travel(row).is_some();
                if let Some(e) = self.externals.get_mut(ei) {
                    e.moved += h * rate;
                    if matches!(e.kind, ExternalKind::Series { .. }) {
                        let (curve, whole) = match row.kind {
                            Kind::External { curve, whole, .. } => (curve, whole),
                            _ => (0.0, false),
                        };
                        carried.push(crate::series::Carried {
                            row: ei,
                            end: if whole { row.lambda } else { 2.0 * row.lambda - row.held },
                            curve,
                            travel: h * rate,
                        });
                    }
                    let at_end = base(e.kind) + e.moved;
                    if let Kind::External {
                        kind,
                        start,
                        was,
                        curve,
                        end,
                        spring,
                        gives,
                        turns,
                        saturated,
                        mean,
                        whole,
                        hold,
                        ..
                    } = &mut row.kind
                    {
                        *end = Some(at_end);
                        let at = At {
                            c: row.c,
                            start: *start,
                            was: *was,
                            curve: *curve,
                            spring: None,
                            held: if h > 0.0 { row.held / h } else { 0.0 },
                            gives: *gives,
                            turns: false,
                            saturated: *saturated,
                            mean: *mean,
                            whole: *whole,
                        };
                        *spring = spring_force(*kind, at, row.lambda, h, (rate, at_end));
                        // It goes on at `2 u − u₀` where the positions went at the mean rate `u`; and one whose force
                        // is its mean may ring in its place too, its force turning about as its rate does.
                        *turns = *was * (2.0 * rate - *was) < 0.0 || *mean && *start * (*start + h * rate) < 0.0;
                        // Where something else turned it round, a gear that took up its first rate, the mean of that rate and
                        // the one it leaves is not the one its place went by: its damper pushed it on, 335 kJ from 228
                        // (decisions §1303). It then reads the mean of the rate it went by and the one it leaves.
                        if *mean && *was * rate < 0.0 {
                            *was = rate;
                        }
                        let v = if h > 0.0 { rate - (row.c - *start) / h } else { rate };
                        *hold = on_coordinates && holds_in_projection(*kind, at, row.lambda, h, v);
                    }
                }
            }
        }
        let mut stuck = crate::series::carry(self.externals, &carried, h);
        stuck.sort_unstable();
        for row in rows.iter_mut().flatten() {
            if let (Owner::External(ei), Kind::External { stuck: held, .. }) = (row.owner, &mut row.kind) {
                *held = stuck.binary_search(&ei).is_ok();
            }
        }
    }

    /// Reads each external row on joints' coordinates alone where the substep's projection left its joints (a
    /// coupling's, a stop's or a loop's, `project.rs`): its position at the substep's start and its joints' travel
    /// since, `start + Σ jₓ (q − q_start)`, both its carried position and the end its spring is read at while relaxing.
    /// Moved on by `h J v` alone, it missed what the projection moved its joints by: a spring across a shaft in a ratio
    /// coupling read its twist short by the coupling's share of each substep's correction, which built up over the
    /// steps, and a stop on a coupled shaft read a gap the coupling had taken (issue #114). A row with a body's side
    /// has no coordinate to read its travel from: where the loops' and couplings' projection moved its bodies, its end
    /// was read again after it ([`Part::external_moves`]), and the difference goes to its move and, while its tread
    /// holds, to its carcass.
    pub(crate) fn measure_externals(&mut self, rows: &mut [Vec<Row>], h: f64) {
        for row in rows.iter_mut().flatten() {
            let Owner::External(ei) = row.owner else { continue };
            let Some(at) = self.line_place(ei).or_else(|| match row.kind {
                Kind::External { start, .. } => self.coordinate_travel(row).map(|travel| start + travel),
                _ => None,
            }) else {
                if let (Some(e), Kind::External { end: Some(at), stuck, .. }) = (self.externals.get_mut(ei), row.kind) {
                    let shift = at - (base(e.kind) + e.moved);
                    e.moved += shift;
                    if let (true, ExternalKind::Series { deflection, .. }) = (stuck, &mut e.kind) {
                        *deflection += shift;
                    }
                }
                continue;
            };
            if let (Some(e), Kind::External { kind, start, curve, end, spring, gives, mean, .. }) =
                (self.externals.get_mut(ei), &mut row.kind)
            {
                e.moved = at - base(e.kind);
                *curve += end.map_or(0.0, |end| at - end);
                if let (Some(force), Some(was)) = (spring.as_mut(), *end) {
                    *force = moved_on(*force, *kind, (*mean, *gives, h), *start, (was, at));
                }
                *end = Some(at);
            }
        }
    }

    /// A row's `J v` now, with every tree's pending impulses applied; over a substep `h`, its true rate, with the free
    /// motion's travel beyond `h J v` (`Kind::External`).
    fn external_rate(&mut self, row: &Row, h: Option<f64>) -> f64 {
        let mut v = match (row.kind, h) {
            (Kind::External { start, .. }, Some(h)) if h > 0.0 => (row.c - start) / h,
            _ => 0.0,
        };
        for s in &row.sides {
            v += match *s {
                Side::Still => 0.0,
                Side::Body { tree, link, j, .. } => {
                    self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).0.dot(j))
                }
                Side::Dof { tree, link, j } => self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).1.dot(j)),
            };
        }
        v
    }
}

/// An external row's terms (`block.rs`, `Terms`) at its velocity `v`: of kind `kind`, at its position `c` (with the
/// drift, `drift.rs`, so `c + h J v` is where the substep leaves it), its impulse `lambda` as it stands, over a substep
/// `h`, biased or `relaxing`.
pub(crate) fn external_terms(kind: ExternalKind, at: At, lambda: f64, h: f64, v: f64, relaxing: bool) -> Terms {
    let rigid = |r: f64, lo: f64, hi: f64| Terms { r, lo, hi, soft: 0.0 };
    let c = at.c;
    // While biased, a rate or a damper reads the row's true rate, `v` and the free motion's travel beyond `h J v`
    // (`Kind::External`), which is what moves the positions: a body held still under gravity, its free motion's drift
    // taken back, then stands still. While relaxing, the positions are moved, and the rate is the velocity kept, `v`
    // alone, as a contact that pushed keeps no closing rate (`solve.rs`): read so in both passes, a spring holding a
    // cube under gravity kept it moving at `−g h / 2` in a still position, its damper pushing 32 N for nothing.
    let free = if relaxing { 0.0 } else { c - at.start };
    let true_rate = v + free / h;
    // Closing a gap `c` at most to zero; an overlap pushed out while biased, at no more than `MAX_PUSH`. Relaxing, a
    // row that pushed has closed its gap already (the biased pass took it there), so it allows no closing rate at all:
    // read as built, it kept the rate that closing had needed, as a joint stop did (`Part::stop_gap`).
    let one_sided = |c: f64| {
        if relaxing {
            if lambda > 0.0 { 0.0 } else { kn_math::det::max(c, 0.0) / h }
        } else if c > 0.0 {
            c / h
        } else {
            kn_math::det::max(c / h, -MAX_PUSH)
        }
    };
    match kind {
        ExternalKind::Bounded { cap, slope, rate } => {
            let most = h * kn_math::det::max(cap + slope * true_rate.abs(), 0.0);
            // Held at its cap, the row is a steady force on its sides, as a crush zone folding at its force is, and
            // moves the positions with half the substep's impulse while biased, the relaxing pass giving the rest (the
            // trapezoid rule, as for `Crush` below). Given whole while biased, a drive at its cap moved its sides as if
            // it had pushed for twice the substep, and a drive of 1 kN folded a crush zone of 1.5 kN, whose half held
            // it back. Short of its cap, it is rigid up to the whole of it in both passes. Saturated is read from the
            // last substep (`At::saturated`).
            let hi = if at.saturated && !relaxing { 0.5 * most } else { most };
            rigid(true_rate - rate, -hi, hi)
        }
        ExternalKind::OneWay { rate } => rigid(true_rate - rate, 0.0, f64::INFINITY),
        // As a bounded row, held at its cap.
        ExternalKind::Resist { cap, rate } => {
            let most = h * kn_math::det::max(cap, 0.0);
            rigid(true_rate - rate, 0.0, if at.saturated && !relaxing { 0.5 * most } else { most })
        }
        ExternalKind::Unilateral { .. } => rigid(v + one_sided(c), 0.0, f64::INFINITY),
        ExternalKind::Crush { cap, stroke, .. } => {
            let most = h * kn_math::det::max(cap, 0.0);
            let bottom = c + stroke;
            if bottom > 0.0 {
                // Within the stroke: the overlap is crushed, so the row only stops it growing, at no more than the cap;
                // but the zone bottoms out at the stroke's end, rigid there, as a speculative contact is at its
                // surface: a move that would carry the overlap past it at the rate it has now, its last impulse applied
                // (the cap's while it crushes), is stopped there instead, at whatever force that takes. Capped through
                // that substep, the overlap went past the stroke and was pushed back out, the crushed zone seeming to
                // spring back. Relaxing, a zone that took more than its cap has bottomed out and keeps no closing rate.
                if relaxing {
                    let close = if lambda > 0.0 { 0.0 } else { kn_math::det::max(c, 0.0) / h };
                    return rigid(v + close, 0.0, if lambda > most { f64::INFINITY } else { most });
                }
                if bottom + h * v < 0.0 {
                    return rigid(v + bottom / h, 0.0, f64::INFINITY);
                }
                // Folding at its force, the zone is a steady force on its sides, as a pushing force is: the biased pass
                // moves the positions with half the substep's impulse and the relaxing pass gives the rest, as a
                // compliant row's does (the trapezoid rule, `C₁ = C₀ + h (u₀ + u₁) / 2`). Given whole in the biased
                // pass, it moved them as if it had pushed for twice the substep, and a cube pushed past the force
                // crept, or stood still while its velocity grew.
                rigid(v + kn_math::det::max(c, 0.0) / h, 0.0, if at.whole { most } else { 0.5 * most })
            } else {
                rigid(v + one_sided(c + stroke), 0.0, f64::INFINITY)
            }
        }
        ExternalKind::Series { stiffness, damping, deflection, tread, drift, cap } => crate::series::terms(
            crate::series::Carcass { stiffness, damping, deflection, tread, drift, cap },
            at,
            h,
            v,
            relaxing,
        ),
        ExternalKind::Compliant { stiffness, damping, least, most, .. } => {
            let s = h * stiffness + damping;
            if s <= 0.0 {
                // Neither a spring nor a damper (the world refuses one): no force.
                return rigid(v, 0.0, 0.0);
            }
            if at.mean {
                return averaged((stiffness, damping), (least, most), at, h, (v, true_rate));
            }
            if let Some(spring) = at.spring {
                // Relaxing, the move done: `F = −k C₁ − c J v`, the spring's part known. What stills its ringing reads
                // the rate beside the free motion's curvature: a body at rest under it keeps the rate `−curve / h`,
                // which the curvature takes back each substep.
                let within = least < spring && spring < most;
                let rings = if at.turns && within { ringing(stiffness, at.gives, h) } else { 0.0 };
                let (spring, damping) = (spring - rings * at.curve / h, damping + rings);
                if damping > 0.0 {
                    return Terms { r: v - spring / damping, lo: h * least, hi: h * most, soft: 1.0 / (h * damping) };
                }
                let push = (h * spring).clamp(h * least, h * most);
                return rigid(v, push, push);
            }
            if at.whole {
                // Biased, on sides that move by their end rates: backward Euler, `λ = −h (k C₀ + (h k + c) u₁)`.
                return Terms {
                    r: true_rate + stiffness * at.start / s,
                    lo: h * least,
                    hi: h * most,
                    soft: 1.0 / (h * s),
                };
            }
            // Biased, moving the positions as the free motion moves them under a steady force, by the mean of the start
            // and end rates (`At`): `C₁ = C₀ + h u`, `u = (u₀ + u₁) / 2` the true rate, and half the substep's impulse
            // of `F = −k C₁ − c u`, the other half the relaxing pass's, whose damper then reads the rate it leaves. So
            // `λ = −(h / 2)(k C₀ + (h k + c) u)`, whose work on the row, `F h u`, is never more than its spring gives
            // up, whatever the stiffness: `ΔE = −(½ k h + c) h u²`. With the damper at `u₁` here too it is `−c h u₁ u`,
            // a gain where a stiff spring turns the row round within the substep: 1.4 t met at once by 85 radians a
            // step at half of critical left 3 times its energy in the spring (decisions §865). Where the substep
            // follows the spring the damper does read `u₁ = 2 u − u₀`, the rate the relaxing pass leaves, so the
            // positions go by the rates kept: a car let fall on its shock absorbers went 5.9 mm off its own law by the
            // mean rate, and 3.3 by this. Between the two, `damped_at` says how much of each.
            let (of_mean, of_start) = damped_at((stiffness, damping), at.gives, h);
            let s = h * stiffness + of_mean * damping;
            if s <= 0.0 {
                return rigid(true_rate, 0.0, 0.0);
            }
            Terms {
                r: true_rate + (stiffness * at.start + of_start * damping * at.was - at.held) / s,
                lo: 0.5 * h * (least + at.held),
                hi: 0.5 * h * (most + at.held),
                soft: 2.0 / (h * s),
            }
        }
    }
}

/// Whether an external row of kind `kind`, standing `at`, with impulse `lambda` after the biased pass at the velocity
/// `v`, over a substep `h`, is held where the pass left it by the projection: rigid (no compliance), and bound, its
/// impulse strictly inside its bounds (a stop or a one-way row that pushed, a clutch or a resisting row that stuck).
/// Such a row is an equality for that substep, as a joint's stop that pushes or its friction that sticks is
/// (`project.rs`): left out, the projection of a coupling in its block put the coupling's correction on the side the
/// row held, and a rigid clutch under load drifted by the free motion's curvature each substep (issue #114).
fn holds_in_projection(kind: ExternalKind, at: At, lambda: f64, h: f64, v: f64) -> bool {
    // A series row's bound is its friction ellipse, shared with its partner (`series.rs`): never an equality here.
    if matches!(kind, ExternalKind::Series { .. }) {
        return false;
    }
    let t = external_terms(kind, at, lambda, h, v, false);
    t.soft == 0.0 && t.lo < lambda && lambda < t.hi
}

/// Where an external row stands for its terms: its position with the drift, `c`; at the substep's start, `start`, and
/// its rate then, `was`; the free motion's curvature along it, `curve` (`Scene::free_motion`); relaxing, where the
/// biased pass's move left it, `end`; and whether a bounded or a resisting row was held at its cap over the last
/// substep, or is new, `saturated` (`Kind::External`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct At {
    pub(crate) c: f64,
    pub(crate) start: f64,
    pub(crate) was: f64,
    pub(crate) curve: f64,
    /// A compliant row's spring's force as the biased pass took it (`external/spring.rs`), once it has moved the
    /// positions.
    pub(crate) spring: Option<f64>,
    /// The force a compliant row held through the free motion (`Scene::held_external`).
    pub(crate) held: f64,
    /// How fast an impulse along it alone sets its sides going (`Kind::External`).
    pub(crate) gives: f64,
    /// Whether its rate turned round within the substep's move (`Kind::External`).
    pub(crate) turns: bool,
    pub(crate) saturated: bool,
    /// Whether a compliant row's force is its mean over the substep (`averaged`).
    pub(crate) mean: bool,
    /// Whether its sides move by their end rates (`Scene::moves_whole`).
    pub(crate) whole: bool,
}

/// A kind's gap or position as set (0 for one that holds neither).
fn base(kind: ExternalKind) -> f64 {
    match kind {
        ExternalKind::Unilateral { gap } | ExternalKind::Crush { gap, .. } => gap,
        ExternalKind::Compliant { position, .. } => position,
        ExternalKind::Bounded { .. }
        | ExternalKind::OneWay { .. }
        | ExternalKind::Resist { .. }
        | ExternalKind::Series { .. } => 0.0,
    }
}

/// How far a row `j` on link `k` of a tree that holds forces moved through the free motion of a substep `h`, read from
/// the link's poses at the substep's start and the free motion's end: the travel of the link's material point at the
/// row's reference point along the row's force, and its turn (the rotation vector between the two orientations) along
/// its moment. With it, the start rate that travel and the free motion's end rate average to, as a joint's
/// (`free_motion`), and the travel's curvature beyond the trapezoid on the link's true rates.
///
/// Read by the trapezoid rule on the start and end velocities instead, it missed the free motion's curvature, which a
/// damped joint gives as its damper takes up the rate: a block on a damped, sprung slider, standing still on a spring
/// row, was read as moving 2.1 µm a substep, and the row drifted 3.7 mm from it in 10 s (`kn-physics` test
/// `a_spring_row_on_a_damped_sprung_slider_settles_under_its_weight`).
fn body_travel(k: &kn_articulation::Link, j: kn_body::Sv, h: f64) -> (f64, f64, f64) {
    let (now, then) = (k.pose, k.rk.pose_start);
    let at = k.dyn_.at;
    let was_at = then.transform_point(now.inverse().transform_point(at));
    let turn = kn_math::rotation_vector(now.rotation * then.rotation.inverse());
    let travel = j.lin.dot(at - was_at) + j.ang.dot(turn);
    let (start, free) = (k.rk.v_start.dot(j), k.v.dot(j));
    let was = if h > 0.0 { 2.0 * travel / h - free } else { start };
    (travel, was, travel - 0.5 * h * (start + free))
}

impl Part<'_> {
    /// Where the links under each external row's bodies stand before the loops and couplings are projected, by row
    /// (`None` for a side that is no body).
    pub(crate) fn external_places(&mut self, rows: &[Row]) -> Vec<(usize, [Option<Pose>; 3])> {
        let statics = self.statics;
        let mut out = Vec::new();
        for (i, row) in rows.iter().enumerate().filter(|(_, r)| matches!(r.kind, Kind::External { .. })) {
            let mut poses = [None; 3];
            for (slot, side) in poses.iter_mut().zip(&row.sides) {
                if let Side::Body { tree, link, .. } = *side
                    && let Some(t) = self.trees.get_mut(tree)
                {
                    t.fresh_path(statics, link);
                    *slot = t.links.get(link).map(|l| l.pose);
                }
            }
            if poses.iter().any(Option::is_some) {
                out.push((i, poses));
            }
        }
        out
    }

    /// Moves each row's end, and the travel its rates never carried, to where the projection left the bodies it had
    /// placed `before` it ([`Part::external_places`]). Left out, a row held where the free motion's curvature had put
    /// its body, though the loops then took it back: on a car whose wheels hang on double wishbones, whose light struts
    /// the free motion throws a millimetre a substep, a parked tyre's carcass bent by 40 % of what its patch had moved,
    /// and held the car down by a third of its side stiffness.
    ///
    /// A row between bodies alone, each on a tree that holds forces, is read whole from the substep's start, `J` times
    /// what each has moved and turned since. A row on a body that stands still then reads where it stands: summed from
    /// the free motion, the solve and the projection, each to first order in its own turn, a loop's row read 2 µm a
    /// substep that its body never moved. A row with a joint's side adds what each body moved in the projection.
    pub(crate) fn external_moves(&mut self, rows: &mut [Row], before: &[(usize, [Option<Pose>; 3])], h: f64) {
        for (i, poses) in before {
            let Some(row) = rows.get_mut(*i) else { continue };
            let (mut shift, mut taken) = (0.0, false);
            let (mut travel, mut whole) = (0.0, true);
            for (side, was) in row.sides.iter().zip(poses) {
                let (tree, link, j) = match *side {
                    Side::Body { tree, link, j, .. } => (tree, link, j),
                    Side::Dof { .. } => {
                        whole = false;
                        continue;
                    }
                    Side::Still => continue,
                };
                let (Some(was), Some(l)) = (*was, self.trees.get(tree).and_then(|t| t.links.get(link))) else {
                    whole = false;
                    continue;
                };
                if self.holds(tree) {
                    travel += along(j, l.rk.pose_start, l.pose);
                } else {
                    whole = false;
                }
                // A body the projection left where it was moves by exactly nothing, not by rounding.
                if l.pose != was {
                    taken = true;
                    shift += along(j, was, l.pose);
                }
            }
            if let Kind::External { kind, start, end: Some(end), curve, spring, gives, mean, .. } = &mut row.kind
                && taken
            {
                if whole {
                    shift = *start + travel - *end;
                }
                if let Some(force) = spring.as_mut() {
                    *force = moved_on(*force, *kind, (*mean, *gives, h), *start, (*end, *end + shift));
                }
                *end += shift;
                *curve += shift;
            }
        }
    }
}

/// How far a link has gone along a row's direction `j` from one pose to another: `j`'s force along the way of its
/// centre, which `j` is given about, and its moment along the turn. The turn of a wheel that rolls is so read as an arc
/// of its tread, not as the way of one point of it.
fn along(j: kn_body::Sv, from: Pose, to: Pose) -> f64 {
    j.lin.dot(to.position - from.position) + j.ang.dot(turned(from, to))
}

/// The turn from one pose to another, a rotation vector in world axes.
fn turned(from: Pose, to: Pose) -> kn_math::DVec3 {
    kn_math::rotation_vector(to.rotation * from.rotation.inverse())
}
