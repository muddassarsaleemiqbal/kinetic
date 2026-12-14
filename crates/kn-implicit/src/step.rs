//! One tick: the bodies' free velocities (gravity, the gyroscopic term implicitly), every row group's rows, the system
//! assembled and factorised once a pass, the active set (contacts, joint limits, slack spans) checked against the
//! solution and the pass repeated while it changed, then the move and the free coordinates and ropes after it.

mod assemble;
mod check;

use std::time::Instant;

use kn_math::{DMat3, DQuat, DVec3, det};

use crate::body::Body;
use crate::rows::find_contacts;
use crate::solver::Solver;

/// The skew matrix of `a` (`[a]× b = a × b`).
fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, a.z, -a.y), DVec3::new(-a.z, 0.0, a.x), DVec3::new(a.y, -a.x, 0.0))
}

/// The angular velocity after the gyroscopic term over `h`, implicitly: one Newton step on
/// `I (ω − ω₀) + h ω × I ω = 0` in the body's frame (Catto, "Numerical Methods", GDC 2015).
fn gyroscopic(b: &Body, h: f64) -> DVec3 {
    let r = DMat3::from_quat(b.q);
    let w = r.transpose() * b.w;
    let iw = b.inertia * w;
    let f = w.cross(iw) * h;
    let j = b.inertia + (skew(w) * b.inertia - skew(iw)) * h;
    if j.determinant().abs() <= 0.0 {
        return b.w;
    }
    r * (w - j.inverse() * f)
}

/// `q` turned by the rotation vector `t` (world), deterministically.
fn turn(q: DQuat, t: DVec3) -> DQuat {
    let angle = t.length();
    if angle <= 0.0 {
        return q;
    }
    let (s, c) = det::sin_cos(0.5 * angle);
    let a = t / angle * s;
    (DQuat::from_xyzw(a.x, a.y, a.z, c) * q).normalize()
}

impl Solver {
    /// Advances one step.
    pub fn step(&mut self) {
        let start = Instant::now();
        let timed = self.stats.assemble + self.stats.factor;
        let h = self.settings.step;
        let g = self.settings.gravity;
        let free: Vec<(DVec3, DVec3)> = self
            .bodies
            .iter()
            .map(|b| if b.fixed { (DVec3::ZERO, DVec3::ZERO) } else { (b.v + g * h, gyroscopic(b, h)) })
            .collect();
        let old = core::mem::take(&mut self.contacts);
        self.contacts = find_contacts(&self.bodies, &self.surfaces, self.settings.margin, h, &old);
        for rope in &mut self.ropes {
            rope.locate(&self.bodies);
            for s in &mut rope.spans {
                s.taut = (s.b - s.a).length() > s.free - self.settings.margin;
            }
        }
        for j in &mut self.joints {
            let next = j.q + h * j.qd;
            j.limit = match j.limits {
                Some([lo, _]) if next <= lo => -1,
                Some([_, hi]) if next >= hi => 1,
                _ => 0,
            };
        }
        let mut x = vec![0.0; self.pattern.unknowns];
        let passes = self.settings.passes.max(1);
        for pass in 0..passes {
            let t0 = Instant::now();
            self.assemble(&free, &mut x, pass > 0);
            let t1 = Instant::now();
            let partial = self.settings.partial;
            match (partial && pass > 0).then(|| self.factor.refactor(&self.pattern)).flatten() {
                Some(redone) => {
                    self.stats.partial += 1;
                    self.stats.redone += u64::try_from(redone).unwrap_or(u64::MAX);
                }
                None => self.factor.factor(&self.pattern, partial),
            }
            let t2 = Instant::now();
            self.factor.solve(&self.pattern, &mut x);
            self.stats.assemble += (t1 - t0).as_secs_f64();
            self.stats.factor += (t2 - t1).as_secs_f64();
            self.stats.factorisations += 1;
            self.stats.raised += u64::try_from(self.factor.raised).unwrap_or(u64::MAX);
            let changed = self.check(&x);
            if !changed || pass + 1 == passes {
                break;
            }
        }
        self.advance(&x);
        self.stats.steps += 1;
        let inner = self.stats.assemble + self.stats.factor - timed;
        self.stats.rest += (start.elapsed().as_secs_f64() - inner).max(0.0);
        self.time += h;
    }

    /// Body `i`'s new velocity in `x`.
    pub(crate) fn velocity(&self, i: usize, x: &[f64]) -> (DVec3, DVec3) {
        let Some(g) = self.group_of.get(i).copied().flatten() else { return (DVec3::ZERO, DVec3::ZERO) };
        let o = self.pattern.offset.get(g).copied().unwrap_or(0);
        let at = |k: usize| x.get(o + k).copied().unwrap_or(0.0);
        (DVec3::new(at(0), at(1), at(2)), DVec3::new(at(3), at(4), at(5)))
    }

    /// The move: new velocities, poses, free coordinates and ropes.
    fn advance(&mut self, x: &[f64]) {
        let h = self.settings.step;
        let before: Vec<(DVec3, DQuat)> = self.bodies.iter().map(|b| (b.x, b.q)).collect();
        let vel: Vec<(DVec3, DVec3)> = (0..self.bodies.len()).map(|i| self.velocity(i, x)).collect();
        let first = self.pattern.dims.len() - self.rows.len();
        for j in &mut self.joints {
            let moves = [j.a, j.b].iter().any(|&i| self.bodies.get(i).is_some_and(|b| !b.fixed));
            let o = self.pattern.offset.get(first + j.group).copied().unwrap_or(0);
            j.force = if moves {
                j.anchor_axes(&self.bodies)
                    .into_iter()
                    .enumerate()
                    .map(|(k, t)| t * (-x.get(o + k).copied().unwrap_or(0.0) / h))
                    .sum()
            } else {
                DVec3::ZERO
            };
        }
        for (b, &(v, w)) in self.bodies.iter_mut().zip(&vel) {
            if b.fixed {
                continue;
            }
            b.v = v;
            b.w = w;
            b.x += v * h;
            b.q = turn(b.q, w * h);
        }
        let bodies = &self.bodies;
        for j in &mut self.joints {
            let (q, qd) = j.measure(bodies);
            j.q = q;
            j.qd = qd;
            if j.limit != 0 || j.fric != 0 {
                j.q_hold = j.q;
            }
        }
        for rope in &mut self.ropes {
            rope.carry(&before, bodies, h);
        }
    }
}
