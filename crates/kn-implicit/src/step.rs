//! One tick: the bodies' free velocities (gravity, the gyroscopic term, `spin.rs`), every row group's rows, the system
//! assembled and factorised once a pass, the active set (contacts, joint limits, slack spans) checked against the
//! solution and the pass repeated while it changed, then the move and the free coordinates and ropes after it.

mod assemble;
mod check;
mod relax;
pub(crate) mod spin;
mod steady;
#[cfg(test)]
mod tests;
mod whip;

use std::time::Instant;

use kn_math::{DMat3, DVec3};
use rayon::prelude::*;

use crate::body::{Body, Light};
use crate::model::Kind;
use crate::rows::{Joints, Unit, find_contacts};
use crate::solver::Solver;
pub(crate) use check::least;
pub(crate) use spin::{Fast, find};

/// How many passes find friction's bounds along with the rest, and how many times they are found again after those.
pub(crate) const TOGETHER: usize = 12;
pub(crate) const AGAIN: usize = 5;
/// The fewest units a thread takes at a time, some 50 µs of work: a machine of fewer than twice as many keeps to one.
const UNITS: usize = 64;
/// The joints and row groups of a machine that is worth several threads, and the fewest that one then takes at a time, some 30 µs of work.
/// Handing out those of a train of 642 cost a tenth of its step on four threads, and those of 1,430 saves as much (§1555).
const WIDE: usize = 1000;
const APIECE: usize = 256;

/// The fewest of `n` joints or row groups that a thread takes at a time: all of them where there are few.
const fn apiece(n: usize) -> usize {
    if n < WIDE { WIDE } else { APIECE }
}

impl Solver {
    /// Advances one step.
    pub fn step(&mut self) {
        let start = Instant::now();
        self.settle_rows();
        let timed = self.stats.assemble + self.stats.factor;
        let h = self.settings.step;
        let g = self.settings.gravity;
        for rope in &self.ropes {
            rope.hang_weights(&mut self.bodies, g);
        }
        let mut free = core::mem::take(&mut self.scratch.free);
        free.clear();
        self.find_fast(h);
        let mut inertia = core::mem::take(&mut self.scratch.inertia);
        inertia.clear();
        inertia.extend(self.bodies.iter().zip(&self.group_of).map(|(b, g)| match g {
            Some(_) => b.world_inertia(),
            None => DMat3::ZERO,
        }));
        free.extend(self.bodies.iter().enumerate().map(|(i, b)| {
            if b.fixed || b.asleep || b.merged_into.is_some() {
                (DVec3::ZERO, DVec3::ZERO)
            } else {
                let t = find(&self.fast, i).and_then(|f| f.turning);
                let mut v = b.v + g * h;
                let mut w = t.map_or_else(|| self.unturned(i, b, &inertia), |t| t.aims);
                let tm = b.total_mass();
                if tm > 0.0 && b.ext_force != DVec3::ZERO {
                    v += b.ext_force * (h / tm);
                }
                if t.is_none() && b.ext_torque != DVec3::ZERO {
                    w += b.world_inv_inertia() * (b.ext_torque * h);
                }
                (v, w)
            }
        }));
        self.scratch.inertia = inertia;
        let mut old_contacts = core::mem::take(&mut self.scratch.old_contacts);
        core::mem::swap(&mut self.contacts, &mut old_contacts);
        kn_math::profile::phase("implicit: find_contacts", || {
            find_contacts(
                &self.bodies,
                &self.group_of,
                &self.surfaces,
                self.settings.margin,
                h,
                &old_contacts,
                &mut self.contacts,
            );
        });
        self.scratch.old_contacts = old_contacts;
        kn_math::profile::phase("implicit: pairs.detect", || {
            self.pairs.detect(&self.bodies, &self.group_of, &self.surfaces, &self.settings);
            self.pairs.sync_kkt_warm(&self.bodies, &self.group_of);
        });
        self.prepare_constraints(h);
        self.prepare_externals();
        let mut x = core::mem::take(&mut self.scratch.x);
        x.clear();
        x.resize(self.pattern.unknowns, 0.0);
        if self.pattern.unknowns > 0 {
            kn_math::profile::phase("implicit: kkt", || self.solve_tight(&free, &mut x));
            self.follow_whips(&mut x);
        }
        self.relax_deep_contacts(&free, &mut x);
        let mut vel = core::mem::take(&mut self.scratch.vel);
        vel.clear();
        vel.extend((0..self.bodies.len()).map(|i| {
            if self.group_of.get(i).copied().flatten().is_some() {
                self.velocity(i, &x)
            } else {
                free.get(i).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO))
            }
        }));
        self.scratch.moving.clear();
        if !self.pairs.contacts.is_empty() {
            // Append one zero velocity slot for static surfaces so pair sweeps read/write `vel` in place with no copy.
            vel.push((DVec3::ZERO, DVec3::ZERO));
            self.solve_pair_contacts(&mut x, &mut vel, h);
            let _ = vel.pop();
        }
        kn_math::profile::phase("implicit: advance", || self.advance(&x, &vel));
        self.scratch.free = free;
        self.scratch.x = x;
        self.scratch.vel = vel;
        self.stats.steps += 1;
        let inner = self.stats.assemble + self.stats.factor - timed;
        self.stats.rest += (start.elapsed().as_secs_f64() - inner).max(0.0);
        self.time += h;
    }

    /// Body `i`'s spin with nothing to turn it: its gyroscopic term taken at the step's end. `inertia` is every body's in the system.
    fn unturned(&self, i: usize, b: &Body, inertia: &[DMat3]) -> DVec3 {
        let known = self.group_of.get(i).copied().flatten().and_then(|_| inertia.get(i)).copied();
        spin::damped((b, self.axles.get(i).copied().flatten()), known, self.settings.step)
    }

    fn solve_pair_contacts(&mut self, x: &mut [f64], vel: &mut [(DVec3, DVec3)], h: f64) {
        let mut old_kkt = core::mem::take(&mut self.scratch.old_kkt);
        old_kkt.clear();
        old_kkt.extend_from_slice(&self.pairs.kkt_impulses);
        kn_math::profile::phase("implicit: pairs.solve", || {
            self.pairs.solve(&mut self.bodies, &self.group_of, vel, &mut self.scratch.moving, h);
        });
        if self.pattern.unknowns > 0 {
            let mut dx = core::mem::take(&mut self.scratch.dx);
            dx.clear();
            dx.resize(self.pattern.unknowns, 0.0);
            let mut kkt_hit = false;
            for (i, (&(nf, nt), &(of, ot))) in self.pairs.kkt_impulses.iter().zip(&old_kkt).enumerate() {
                let (df, dt) = (nf - of, nt - ot);
                if df.length_squared() + dt.length_squared() > 0.0
                    && let Some(g_idx) = self.group_of.get(i).copied().flatten()
                    && let Some(&o) = self.pattern.offset.get(g_idx)
                    && let Some(dst) = dx.get_mut(o..o + 6)
                {
                    dst.copy_from_slice(&[df.x, df.y, df.z, dt.x, dt.y, dt.z]);
                    kkt_hit = true;
                }
            }
            if kkt_hit {
                self.factor.solve(&self.pattern, &mut dx);
                for (xi, dxi) in x.iter_mut().zip(&dx) {
                    *xi += *dxi;
                }
                for (i, v) in vel.iter_mut().enumerate() {
                    if self.group_of.get(i).copied().flatten().is_some() {
                        *v = self.velocity(i, x);
                    }
                }
            }
            self.scratch.dx = dx;
        }
        self.scratch.old_kkt = old_kkt;
    }

    fn prepare_constraints(&mut self, h: f64) {
        for rope in &mut self.ropes {
            rope.locate(&self.bodies);
            for s in &mut rope.spans {
                s.taut = (s.b - s.a).length() > s.free - self.settings.margin;
            }
        }
        // Each stop starts from where the last step left it, as an active-set method starts a problem near the last
        // one's solution from that solution's working set (Nocedal and Wright, *Numerical Optimization*, 2nd ed.,
        // 2006, section 16.5), with the check's tolerance (`check::STOP_SLOP`) either way: a stop the last step held is
        // held again unless the joint is bound off it by more, and a free joint is held only if bound past it by more.
        // Held at the start whenever the joint was predicted at or past its stop, a joint left resting on its stop by
        // the solve's residual was held, then let go by the check: of the stress fleet's 2,204 passes run again in
        // 4,800 crane steps for a row that changed, 3,125 releases were these; now 840 rows change.
        for j in &mut self.joints {
            let next = j.q + h * j.qd;
            let slop = |held: bool| if held { check::STOP_SLOP } else { -check::STOP_SLOP };
            j.limit = match j.limits {
                Some([lo, _]) if next <= lo + slop(j.limit < 0) => -1,
                Some([_, hi]) if next >= hi - slop(j.limit > 0) => 1,
                _ => 0,
            };
        }
    }

    /// Each external row laid on the bodies and joints as they stand, on the piece of its law it ended the last step on.
    fn prepare_externals(&mut self) {
        if self.units.is_empty() {
            return;
        }
        assemble::keep_frames(&self.joints, &self.bodies, &mut self.scratch.frames);
        let mut whole = vec![0.0; self.bodies.len()];
        for (b, &k) in self.bodies.iter().zip(&self.joined).filter(|(b, _)| !b.fixed) {
            if let Some(m) = whole.get_mut(k) {
                *m += b.total_mass();
            }
        }
        self.scratch.light.clear();
        self.scratch.light.extend(self.bodies.iter().zip(&self.joined).map(|(b, &k)| {
            let (mass, all) = (b.total_mass(), whole.get(k).copied().unwrap_or(0.0));
            Light { mass, inverse: b.world_inv_inertia(), share: if all > 0.0 { mass / all } else { 1.0 } }
        }));
        let joints = Joints { joints: &self.joints, of: &self.joint_of };
        let on = (&self.bodies[..], &self.members[..], &self.scratch.light[..]);
        let rows = (&self.externals[..], &self.given[..]);
        let frames = &self.scratch.frames;
        self.units.par_iter_mut().with_min_len(UNITS).for_each(|unit| unit.begin(rows, on, (joints, frames)));
    }

    fn run_kkt_passes(&mut self, free: &[(DVec3, DVec3)], x: &mut [f64]) {
        let passes = self.settings.passes.max(1);
        for j in &mut self.joints {
            j.turned = false;
        }
        let mut again = 0;
        for pass in 0..passes {
            let t0 = Instant::now();
            kn_math::profile::phase("kkt.assemble", || self.assemble(free, x, pass > 0));
            let t1 = Instant::now();
            let partial = self.settings.partial;
            kn_math::profile::phase("kkt.factor", || {
                match (partial && pass > 0).then(|| self.factor.refactor(&self.pattern)).flatten() {
                    Some(redone) => {
                        self.stats.partial += 1;
                        self.stats.redone += u64::try_from(redone).unwrap_or(u64::MAX);
                    }
                    None => self.factor.factor(&self.pattern, partial),
                }
            });
            let t2 = Instant::now();
            kn_math::profile::phase("kkt.solve", || self.factor.solve_kept(&self.pattern, x));
            self.stats.assemble += (t1 - t0).as_secs_f64();
            self.stats.factor += (t2 - t1).as_secs_f64();
            self.stats.factorisations += 1;
            self.stats.raised += u64::try_from(self.factor.raised).unwrap_or(u64::MAX);
            // Friction's bounds hang on what presses, which hangs on friction. Found together they are soon settled, but for a wedge
            // they may go round without end. Past the first passes they stand while the rest settles, a convex problem whose passes come
            // down to its answer, and are then found again (Kaufman et al., "Staggered projections for frictional contact in multibody
            // systems", *ACM Trans. Graphics* 27(5), 2008).
            let mut changed = kn_math::profile::phase("kkt.check", || self.check(x, pass == 0, pass >= TOGETHER));
            if !changed && pass >= TOGETHER && again < AGAIN {
                again += 1;
                changed = self.rebound();
            }
            if !changed || pass + 1 == passes {
                if changed && !self.units.is_empty() {
                    self.stats.unsettled += 1;
                    self.keep_trial(x);
                }
                break;
            }
        }
    }

    /// Leaves in `x` the velocities the passes got down to, where they ran out before they settled.
    fn keep_trial(&self, x: &mut [f64]) {
        for (g, &(v, w)) in self.group_of.iter().zip(&self.scratch.trial) {
            let Some(at) = g.and_then(|g| self.pattern.offset.get(g)).and_then(|&o| x.get_mut(o..o + 6)) else {
                continue;
            };
            at.copy_from_slice(&[v.x, v.y, v.z, w.x, w.y, w.z]);
        }
    }

    /// Body `i`'s new velocity in `x`.
    pub(crate) fn velocity(&self, i: usize, x: &[f64]) -> (DVec3, DVec3) {
        let Some(g) = self.group_of.get(i).copied().flatten() else { return (DVec3::ZERO, DVec3::ZERO) };
        let o = self.pattern.offset.get(g).copied().unwrap_or(0);
        let at = |k: usize| x.get(o + k).copied().unwrap_or(0.0);
        (DVec3::new(at(0), at(1), at(2)), DVec3::new(at(3), at(4), at(5)))
    }

    /// Adds what the external rows put on the joints' free motions to those joints' reactions: it goes through them.
    fn carry_efforts(&mut self, h: f64) {
        for (joint, effort) in Unit::efforts(&self.externals, &self.given) {
            let Some(at) = self.joint_of.get(joint).copied().flatten() else { continue };
            let Some((j, f)) = self.joints.get_mut(at).zip(self.scratch.frames.get(at)) else { continue };
            match j.kind {
                Kind::Slider => j.reaction_force += f.axis() * (effort.x / h),
                Kind::Hinge => j.reaction_moment += f.axis() * (effort.x / h),
                Kind::Ball => j.reaction_moment += effort / h,
                Kind::Fixed => {}
            }
        }
    }

    /// What each joint bore over the step of `h` whose rows' impulses are in `x`.
    fn bear(&mut self, x: &[f64], h: f64) {
        let first = self.pattern.dims.len() - self.rows.len();
        let track_reactions = self.track_reactions;
        let (bodies, rows, drives, pattern) = (&self.bodies, &self.rows, &self.drives, &self.pattern);
        let least = apiece(self.joints.len());
        let joints = self.joints.par_iter_mut().zip(&self.scratch.frames).with_min_len(least);
        joints.for_each(|(j, frames)| {
            let moves = [j.a, j.b].iter().any(|&i| bodies.get(i).is_some_and(|b| !b.fixed));
            let o = pattern.offset.get(first + j.group).copied().unwrap_or(0);
            if moves {
                j.force = steady::force_in((j, frames), x.get(o..).unwrap_or(&[]), h);
                if track_reactions {
                    j.reaction_at = j.anchor_world(bodies);
                    let (rf, rm) = joint_reaction(
                        j,
                        bodies,
                        rows.get(j.group).map(|(r, _)| r),
                        drives.get(j.group).copied().flatten(),
                        x.get(o..).unwrap_or(&[]),
                        h,
                    );
                    j.reaction_force = rf;
                    j.reaction_moment = rm;
                }
            } else {
                j.force = DVec3::ZERO;
                if track_reactions {
                    j.reaction_at = j.anchor_world(bodies);
                    j.reaction_force = DVec3::ZERO;
                    j.reaction_moment = DVec3::ZERO;
                }
            }
        });
        if track_reactions {
            self.carry_efforts(h);
        }
    }

    /// The move: new velocities, poses, free coordinates, ropes, cargo merging, and sleeping.
    fn advance(&mut self, x: &[f64], vel: &[(DVec3, DVec3)]) {
        let h = self.settings.step;
        let g = self.settings.gravity;
        let has_ropes = !self.ropes.is_empty();
        let mut before = core::mem::take(&mut self.scratch.before);
        if has_ropes {
            before.clear();
            before.extend(self.bodies.iter().map(|b| (b.x, b.q)));
        }
        self.bear(x, h);
        // A loose body moves by the pair sweeps' biased pass and keeps their relaxed velocity (`pair/face.rs`); an
        // articulated one's velocity is the system's, found again after the pair impulses, and it moves by that and
        // by any deep contact's push, which it does not keep (`relax.rs`).
        let moving = core::mem::take(&mut self.scratch.moving);
        let mut fast = self.fast.iter_mut().peekable();
        for (i, (b, &(v, w))) in self.bodies.iter_mut().zip(vel).enumerate() {
            let was = b.prev_w;
            b.prev_v = b.v;
            b.prev_w = b.w;
            b.ext_force = DVec3::ZERO;
            b.ext_torque = DVec3::ZERO;
            if b.fixed || b.asleep || b.merged_into.is_some() {
                continue;
            }
            let loose = self.group_of.get(i).copied().flatten().is_none();
            let (mv, mw) = if loose {
                moving.get(i).copied().unwrap_or((v, w))
            } else {
                self.scratch.push.get(i).map_or((v, w), |&(pv, pw)| (v + pv, w + pw))
            };
            let more = self.scratch.stiffen_k.get(i).map_or(0.0, |k| k.1);
            let axle = self.axles.get(i).copied().flatten();
            let took = fast.next_if(|f| f.body == i).map(|f| {
                let carried = crate::motion::carried((b, axle), mw, h);
                if let Some(t) = &f.turning {
                    f.borne = carried * t.borne(w, (w - (b.w + was) * 0.5) * more);
                }
                carried * w
            });
            b.v = v;
            b.w = took.unwrap_or(w);
            b.x += mv * h;
            b.q = crate::motion::turned((b, axle), mw, h);
        }
        self.scratch.moving = moving;
        let bodies = &self.bodies;
        let least = apiece(self.joints.len());
        let joints = self.joints.par_iter_mut().zip(&mut self.scratch.frames).with_min_len(least);
        joints.for_each(|(j, frames)| {
            if let Some(f) = j.frames(bodies) {
                (j.q, j.qd) = j.measure_in(&f, bodies, h);
                *frames = f;
            }
            if j.limit != 0 || j.fric != 0 {
                j.q_hold = j.q;
            }
        });
        if has_ropes {
            let mut moved = false;
            for rope in &mut self.ropes {
                rope.carry(&before, bodies, h);
                moved |= rope.follow(bodies);
            }
            // A rope that left a rim or took one back has other spans: their rows are laid out again.
            if moved {
                self.lay_out_rows();
            }
        }
        self.scratch.before = before;
        self.cargo.sync_poses(&mut self.bodies);
        if self.settings.cargo {
            self.cargo.check(&mut self.bodies, g, h);
            self.cargo.scan(&mut self.bodies, &self.group_of, &self.pairs.contacts, g, h);
        }
        self.pairs.update_sleep(&mut self.bodies, &self.group_of, h, self.settings.sleep);
    }
}

/// Computes the total reaction `(force, moment)` applied by joint `j` to body `j.b` at `j.reaction_at` (world frame)
/// from its solved KKT Lagrange multipliers `lam` and optional explicit drive effort.
fn joint_reaction(
    j: &crate::rows::Joint,
    bodies: &[Body],
    rows: Option<&crate::rows::Rows>,
    drive: Option<(usize, f64)>,
    lam: &[f64],
    h: f64,
) -> (DVec3, DVec3) {
    let Some(rows) = rows else { return (DVec3::ZERO, DVec3::ZERO) };
    let (slot, sign, body_idx) = if let Some(s) = rows.bodies.iter().take(rows.nb).position(|&b| b == j.b) {
        (s, 1.0, j.b)
    } else if let Some(s) = rows.bodies.iter().take(rows.nb).position(|&b| b == j.a) {
        (s, -1.0, j.a)
    } else {
        return (DVec3::ZERO, DVec3::ZERO);
    };
    let (mut f_sum, mut t_sum) = (DVec3::ZERO, DVec3::ZERO);
    for r in 0..rows.n {
        let mut coeff = -lam.get(r).copied().unwrap_or(0.0) / h;
        if let Some((fr, effort)) = drive
            && fr == r
        {
            coeff += effort;
        }
        let Some(jac) = rows.jac.get(slot).and_then(|rows| rows.get(r)) else { continue };
        f_sum += DVec3::new(jac[0], jac[1], jac[2]) * coeff;
        t_sum += DVec3::new(jac[3], jac[4], jac[5]) * coeff;
    }
    let lever = bodies.get(body_idx).map_or(DVec3::ZERO, |b| j.reaction_at - b.x);
    let force = f_sum * sign;
    let moment = (t_sum - lever.cross(f_sum)) * sign;
    (force, moment)
}
