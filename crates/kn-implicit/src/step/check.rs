//! The active set against a pass's solution: a contact that pulls lets go, one past its friction cone slides, one
//! sliding the wrong way sticks, one about to sink starts pressing; a limit that pulls lets go and one about to be
//! passed holds; a span that would push goes slack and a slack one about to stretch pulls.

use kn_math::DVec3;

use super::assemble::{Footing, contact_rows, six};
use crate::external::{External, Given};
use crate::rows::{Rows, State, Unit, dot6};
use crate::solver::{Owner, Solver};

/// How far past its stop, in metres or radians, a free joint is let reach within a step before the check holds it
/// there. A joint left resting on its stop by the last step is held as the step starts; where its stop then pulls,
/// the check lets it go, and the free solve put it past the stop again by the solve's own residual, 1e-11 rad at the
/// median and 1e-7 at the 90th percentile on the stress fleet's cranes: held again, let go again, so 1,340 of 4,800
/// crane steps ran out of passes with their stops flipping together. An active-set method's tests take a tolerance
/// for that (Nocedal and Wright, *Numerical Optimization*, 2nd ed., 2006, section 16.5); a micrometre or a
/// microradian is far below what a stop's position means and above that residual, and a joint past it by more is
/// held and brought back to its stop by the row (`rows/joint.rs`), so no joint creeps past.
pub(super) const STOP_SLOP: f64 = 1e-6;

/// Row `r`'s rate at the new velocities `vel`.
fn rate(rows: &Rows, r: usize, vel: &[(DVec3, DVec3)]) -> f64 {
    let Some(row) = rows.jac.get(r) else { return 0.0 };
    row.iter().zip(&rows.bodies).take(rows.nb).filter_map(|(j, &i)| vel.get(i).map(|&(v, w)| dot6(j, v, w))).sum()
}

/// Updates one contact's active-set state; returns `(active_set_changed, matrix_block_changed)`.
fn update_contact(c: &mut crate::rows::Contact, mu: [f64; 3], pv: DVec3, off_here: bool, h: f64) -> (bool, bool) {
    let prev_state = c.state;
    let prev_n = c.impulse[0];
    let mut changed = false;
    match c.state {
        State::Stick => {
            if mu[0] < 0.0 {
                c.state = State::Off;
                c.impulse = [0.0; 3];
                c.dropped = true;
                changed = true;
            } else if !off_here {
                c.impulse = mu;
                let t = kn_math::det::hypot(mu[1], mu[2]);
                if t > c.friction * mu[0] {
                    c.state = State::Slip;
                    c.dir = DVec3::new(mu[1], 0.0, mu[2]) / t;
                    c.slipped = true;
                    changed = true;
                }
            }
        }
        State::Slip => {
            if mu[0] < 0.0 {
                c.state = State::Off;
                c.impulse = [0.0; 3];
                c.dropped = true;
                changed = true;
            } else if !off_here {
                let speed = kn_math::det::hypot(pv.x, pv.z);
                if speed > 1e-4 || c.slipped {
                    if speed > 1e-9 {
                        c.dir = DVec3::new(-pv.x / speed, 0.0, -pv.z / speed);
                    }
                    c.impulse = [mu[0], c.dir.x * c.friction * mu[0], c.dir.z * c.friction * mu[0]];
                } else {
                    c.state = State::Stick;
                    c.anchor = DVec3::new(c.point.x, c.anchor.y, c.point.z);
                    c.impulse = [mu[0], 0.0, 0.0];
                    changed = true;
                }
            } else {
                let safe_n = c.impulse[0].min(mu[0]).max(0.0);
                c.impulse = [safe_n, c.dir.x * c.friction * safe_n, c.dir.z * c.friction * safe_n];
            }
        }
        State::Off => {
            c.impulse = [0.0; 3];
            let next_gap = c.point.y - c.anchor.y + h * pv.y;
            if !c.dropped && ((next_gap < 0.0 && pv.y < -1e-4) || next_gap < -5e-4) {
                let speed = kn_math::det::hypot(pv.x, pv.z);
                if speed > 0.02 {
                    c.state = State::Slip;
                    c.dir = DVec3::new(-pv.x / speed, 0.0, -pv.z / speed);
                    c.slipped = true;
                } else {
                    c.state = State::Stick;
                    c.anchor = DVec3::new(c.point.x, c.anchor.y, c.point.z);
                }
                changed = true;
            }
        }
    }
    let mat_changed =
        c.state != prev_state || (c.state == State::Slip && (c.impulse[0] - prev_n).abs() > 0.05 * prev_n.max(1e-3));
    (changed, mat_changed)
}

/// How far to go from the rates the external rows' lines were laid at to those Newton's step on them found: where the
/// convex function the step minimises is least on the way (Castro, Permenter and Han, "An unconstrained convex formulation of
/// compliant contact", *IEEE Trans. Robotics* 39(2), 2023), so the passes come down to its least from anywhere, and never go round.
///
/// Along the way its slope is `s(a) = −Q + A + a Q − B(a)`: `Q` what the bodies' masses put in, `mass`, `A` what the rows' lines take
/// out at the end and `B` what the rows themselves do at `a`, the two that `sum` gives. Joints hold at both ends, and add nothing.
pub(crate) fn least(mass: f64, sum: impl Fn(f64) -> [f64; 2]) -> f64 {
    /// The slope that is least enough, as a share of the one it starts with.
    const FLAT: f64 = 0.05;
    let [line, law] = sum(1.0);
    let from = line - mass;
    let enough = FLAT * from.abs();
    if line - law <= enough {
        return 1.0;
    }
    let (mut lo, mut hi) = ((0.0, from), (1.0, line - law));
    // The Illinois rule: false position, the end that stays halved.
    for _ in 0..24 {
        let a = lo.0 - lo.1 * (hi.0 - lo.0) / (hi.1 - lo.1);
        let s = from + a * mass - sum(a)[1];
        if s.abs() <= enough {
            return a;
        }
        if s < 0.0 {
            (lo, hi.1) = ((a, s), 0.5 * hi.1);
        } else {
            (hi, lo.1) = ((a, s), 0.5 * lo.1);
        }
    }
    lo.0
}

/// Marks row group `k` to be filled again.
fn mark(dirty: &mut [bool], k: usize) {
    if let Some(d) = dirty.get_mut(k) {
        *d = true;
    }
}

impl Solver {
    /// Updates the active set from `x`, the external rows between the bounds they had if those are `fixed`; whether it changed.
    pub(crate) fn check(&mut self, x: &[f64], first: bool, fixed: bool) -> bool {
        let mut vel = core::mem::take(&mut self.scratch.check_vel);
        vel.clear();
        vel.extend((0..self.bodies.len()).map(|i| self.velocity(i, x)));
        self.dirty.fill(false);
        let c = self.check_contacts(&vel);
        let r = self.check_rows(x, &vel);
        let s = self.check_capstan(x, &vel);
        let share = if first || self.units.is_empty() { 1.0 } else { self.search(&vel) };
        let e = self.check_externals(&vel, share, fixed);
        if !self.units.is_empty() {
            if first {
                self.scratch.trial.clone_from(&vel);
            } else {
                for (t, &(v, w)) in self.scratch.trial.iter_mut().zip(&vel) {
                    *t = (t.0 + (v - t.0) * share, t.1 + (w - t.1) * share);
                }
            }
        }
        self.scratch.check_vel = vel;
        c || r || s || e
    }

    /// [`least`] on the way from the velocities the external rows' lines were laid at to `vel`, those Newton's step on them found.
    fn search(&self, vel: &[(DVec3, DVec3)]) -> f64 {
        let mut mass = 0.0;
        for (i, (b, (&(v, w), t))) in self.bodies.iter().zip(vel.iter().zip(&self.scratch.trial)).enumerate() {
            if self.group_of.get(i).copied().flatten().is_some() {
                let turning = super::find(&self.fast, i).and_then(|f| f.turning);
                let (dv, dw) = (v - t.0, w - t.1);
                mass += b.total_mass() * dv.length_squared()
                    + dw.dot(turning.map_or_else(|| b.world_inertia(), |t| t.inertia) * dw);
            }
        }
        least(mass, |a| self.units.iter().map(|u| u.along(vel, a)).fold([0.0; 2], |s, [x, y]| [s[0] + x, s[1] + y]))
    }

    /// Every external row's impulse and rate `share` of the way to the velocities `vel`, and its line for the next pass; whether any
    /// changed.
    fn check_externals(&mut self, vel: &[(DVec3, DVec3)], share: f64, fixed: bool) -> bool {
        self.refill(|unit, externals, given| unit.check(externals, given, (vel, share, fixed)))
    }

    /// Finds the bounds that were fixed afresh from what the rows they hang on give; whether any moved.
    pub(super) fn rebound(&mut self) -> bool {
        !self.units.is_empty() && self.refill(|unit, externals, given| unit.rebound(externals, given))
    }

    /// Has every external row that `changes` filled again; whether any did.
    fn refill(&mut self, mut changes: impl FnMut(&mut Unit, &[External], &mut [Given]) -> bool) -> bool {
        let mut changed = false;
        for unit in &mut self.units {
            if !changes(unit, &self.externals, &mut self.given) {
                continue;
            }
            changed = true;
            if let Some(k) = unit.group {
                mark(&mut self.dirty, k);
            } else if let Some(d) = self.scratch.body_dirty.get_mut(unit.base.bodies[0]) {
                *d = true;
            }
        }
        changed
    }

    fn check_contacts(&mut self, vel: &[(DVec3, DVec3)]) -> bool {
        let s = self.settings;
        let h = s.step;
        let mut changed = false;
        let mut body_off = core::mem::take(&mut self.scratch.body_off);
        body_off.clear();
        body_off.resize(self.bodies.len(), false);
        let mut solved = core::mem::take(&mut self.scratch.solved_c);
        solved.clear();
        let mut on: Option<(usize, Footing)> = None;
        for c in &self.contacts {
            let Some(b) = self.bodies.get(c.body) else {
                solved.push(([0.0; 3], DVec3::ZERO));
                continue;
            };
            let (v, w) = vel.get(c.body).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO));
            let pv = v + w.cross(c.point - b.x);
            let footing = match on {
                Some((i, f)) if i == c.body => f,
                _ => Footing::new(b, &s),
            };
            on = Some((c.body, footing));
            let (rows, n) = contact_rows(c, &footing);
            let u = six(v, w);
            let mut mu = [0.0; 3];
            for (m, row) in mu.iter_mut().zip(rows).take(n) {
                *m = (row.rhs - row.rate(&u)) / row.sigma;
            }
            if c.state != State::Off
                && mu[0] < 0.0
                && let Some(flag) = body_off.get_mut(c.body)
            {
                *flag = true;
            }
            solved.push((mu, pv));
        }
        let mut body_dirty = core::mem::take(&mut self.scratch.body_dirty);
        body_dirty.clear();
        body_dirty.resize(self.bodies.len(), false);
        for (c, &(mu, pv)) in self.contacts.iter_mut().zip(&solved) {
            let off_here = body_off.get(c.body).copied().unwrap_or(false);
            let (state_changed, mat_changed) = update_contact(c, mu, pv, off_here, h);
            changed |= state_changed;
            if mat_changed && let Some(flag) = body_dirty.get_mut(c.body) {
                *flag = true;
            }
        }
        self.scratch.body_dirty = body_dirty;
        self.scratch.body_off = body_off;
        self.scratch.solved_c = solved;
        changed
    }

    fn check_rows(&mut self, x: &[f64], vel: &[(DVec3, DVec3)]) -> bool {
        let first = self.pattern.dims.len() - self.rows.len();
        let impulse = |group: usize, r: usize| {
            let o = self.pattern.offset.get(first + group).copied().unwrap_or(0);
            -x.get(o + r).copied().unwrap_or(0.0)
        };
        let h = self.settings.step;
        let mut changed = false;
        for (k, (rows, owner)) in self.rows.iter().enumerate() {
            match *owner {
                Owner::Joint(ji) => {
                    let Some(j) = self.joints.get_mut(ji) else { continue };
                    if j.limits.is_none() && j.friction <= 0.0 {
                        continue;
                    }
                    let r = j.rows() - 1;
                    let was_limit = j.limit;
                    let was_fric = j.fric;
                    if let Some([lo, hi]) = j.limits {
                        if j.limit != 0 {
                            if impulse(k, r) < 0.0 {
                                j.limit = 0;
                                if j.friction > 0.0 {
                                    j.fric = 0;
                                    j.q_hold = j.q;
                                }
                            }
                        } else {
                            let next = j.q + h * rate(rows, r, vel);
                            if next < lo - STOP_SLOP || next > hi + STOP_SLOP {
                                j.limit = if next < lo { -1 } else { 1 };
                            }
                        }
                    }
                    if j.limit == 0 && was_limit == 0 && j.friction > 0.0 && !j.turned {
                        if j.fric == 0 {
                            let mu = impulse(k, r);
                            let bound = h * j.friction;
                            if mu > bound {
                                j.fric = 1;
                            } else if mu < -bound {
                                j.fric = -1;
                            }
                        } else if rate(rows, r, vel) * f64::from(j.fric) > 1e-9 {
                            j.fric = 0;
                            j.q_hold = j.q;
                        }
                    }
                    // A joint may stop and be found to ask more than its friction has, so it slides on or back; once it
                    // has slid from standing it is through, and no step ends with friction holding past its breakaway.
                    if j.limit == was_limit && was_fric == 0 && j.fric != 0 {
                        j.turned = true;
                    }
                    if j.limit != was_limit || j.fric != was_fric {
                        changed = true;
                        mark(&mut self.dirty, k);
                    }
                }
                Owner::Span(ri, si) => {
                    let Some(rope) = self.ropes.get_mut(ri) else { continue };
                    let skipped = rope.nodes.get(si + 1).is_some_and(|n| n.slip != 0);
                    let tied = si > 0 && rope.nodes.get(si).is_some_and(|n| n.slip != 0);
                    if skipped {
                        continue;
                    }
                    let Some(span) = rope.spans.get_mut(si) else { continue };
                    let mu = impulse(k, 0);
                    if tied {
                        span.impulse = mu;
                        continue;
                    }
                    if span.taut {
                        span.impulse = mu;
                        if mu > 0.0 {
                            span.taut = false;
                            span.impulse = 0.0;
                            changed = true;
                            mark(&mut self.dirty, k);
                        }
                    } else if (span.b - span.a).length() + h * rate(rows, 0, vel) > span.free {
                        span.taut = true;
                        changed = true;
                        mark(&mut self.dirty, k);
                    }
                }
                Owner::Coupling(_) | Owner::External(_) => {}
            }
        }
        changed
    }

    /// Active-set check for ropes sliding over fixed rims (Euler-Eytelwein capstan ratio `e^{μ θ}`).
    fn check_capstan(&mut self, x: &[f64], vel: &[(DVec3, DVec3)]) -> bool {
        let first = self.pattern.dims.len() - self.rows.len();
        let impulse = |group: usize| {
            let o = self.pattern.offset.get(first + group).copied().unwrap_or(0);
            -x.get(o).copied().unwrap_or(0.0)
        };
        let h = self.settings.step;
        let mut changed = false;
        for rope in &mut self.ropes {
            for i in 1..rope.nodes.len().saturating_sub(1) {
                let Some(crate::model::RopePlace::Rim { slip_friction: Some(mu), .. }) =
                    rope.nodes.get(i).map(|n| n.place)
                else {
                    continue;
                };
                let (Some(prev), Some(curr)) = (rope.spans.get(i - 1).copied(), rope.spans.get(i).copied()) else {
                    continue;
                };
                let ratio = kn_math::det::exp(mu.max(0.0) * rope.wrap(i));
                let was = rope.nodes.get(i).map_or(0, |n| n.slip);
                let (next_slip, t_slack) = if was == 0 {
                    let t_in = (-prev.impulse / h).max(0.0);
                    let t_out = (-curr.impulse / h).max(0.0);
                    if t_out > ratio * t_in && t_out > 0.0 {
                        (1, t_in)
                    } else if t_in > ratio * t_out && t_in > 0.0 {
                        (-1, t_out)
                    } else {
                        (0, 0.0)
                    }
                } else {
                    let t_sym = (-impulse(curr.group) / h).max(0.0);
                    let r_tight = rope.span_rate(if was > 0 { i } else { i - 1 }, &self.bodies, vel);
                    if t_sym <= 0.0 || r_tight < -1e-6 { (0, 0.0) } else { (was, 2.0 * t_sym / (1.0 + ratio)) }
                };
                let prev_t = rope.nodes.get(i).map_or(0.0, |n| n.t_slack);
                if let Some(n) = rope.nodes.get_mut(i) {
                    n.slip = next_slip;
                    n.ratio = ratio;
                    n.t_slack = t_slack;
                }
                if next_slip != 0 {
                    // The one row of a sliding rope is its two spans' mean: each has its own side's tension.
                    let (slack, tight) = (-h * t_slack, -h * t_slack * ratio);
                    let (arriving, leaving) = if next_slip > 0 { (slack, tight) } else { (tight, slack) };
                    for (k, impulse) in [(i - 1, arriving), (i, leaving)] {
                        if let Some(s) = rope.spans.get_mut(k) {
                            s.impulse = impulse;
                        }
                    }
                }
                if next_slip != was || (next_slip != 0 && (t_slack - prev_t).abs() > 1e-3 * t_slack.max(1.0)) {
                    changed = true;
                    mark(&mut self.dirty, prev.group);
                    mark(&mut self.dirty, curr.group);
                }
            }
        }
        changed
    }
}
