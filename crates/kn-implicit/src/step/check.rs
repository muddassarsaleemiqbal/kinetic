//! The active set against a pass's solution: a contact that pulls lets go, one past its friction cone slides, one
//! sliding the wrong way sticks, one about to sink starts pressing; a limit that pulls lets go and one about to be
//! passed holds; a span that would push goes slack and a slack one about to stretch pulls.

use kn_math::DVec3;

use super::assemble::contact_rows;
use crate::rows::{Rows, State, dot6};
use crate::solver::{Owner, Solver};

/// Row `r`'s rate at the new velocities `vel`.
fn rate(rows: &Rows, r: usize, vel: &[(DVec3, DVec3)]) -> f64 {
    let Some(row) = rows.jac.get(r) else { return 0.0 };
    row.iter().zip(&rows.bodies).take(rows.nb).filter_map(|(j, &i)| vel.get(i).map(|&(v, w)| dot6(j, v, w))).sum()
}

/// Marks row group `k` to be filled again.
fn mark(dirty: &mut [bool], k: usize) {
    if let Some(d) = dirty.get_mut(k) {
        *d = true;
    }
}

impl Solver {
    /// Updates the active set from `x`; whether it changed.
    pub(crate) fn check(&mut self, x: &[f64]) -> bool {
        let vel: Vec<(DVec3, DVec3)> = (0..self.bodies.len()).map(|i| self.velocity(i, x)).collect();
        let first = self.pattern.dims.len() - self.rows.len();
        let impulse = |group: usize, r: usize| {
            let o = self.pattern.offset.get(first + group).copied().unwrap_or(0);
            -x.get(o + r).copied().unwrap_or(0.0)
        };
        let s = self.settings;
        let h = s.step;
        let mut changed = false;
        self.dirty.fill(false);
        for c in &mut self.contacts {
            let Some(b) = self.bodies.get(c.body) else { continue };
            let (v, w) = vel.get(c.body).copied().unwrap_or((DVec3::ZERO, DVec3::ZERO));
            let pv = v + w.cross(c.point - b.x);
            let (rows, n) = contact_rows(c, b, &s);
            let mut mu = [0.0; 3];
            for (m, (j, sigma, rhs)) in mu.iter_mut().zip(rows).take(n) {
                *m = (rhs - dot6(&j, v, w)) / sigma;
            }
            match c.state {
                State::Stick => {
                    c.impulse = mu;
                    let t = kn_math::det::hypot(mu[1], mu[2]);
                    if mu[0] < 0.0 {
                        c.state = State::Off;
                        c.impulse = [0.0; 3];
                        changed = true;
                    } else if t > c.friction * mu[0] {
                        c.state = State::Slip;
                        c.dir = DVec3::new(mu[1], 0.0, mu[2]) / t;
                        changed = true;
                    }
                }
                State::Slip => {
                    c.impulse = [mu[0], c.dir.x * c.friction * mu[0], c.dir.z * c.friction * mu[0]];
                    if mu[0] < 0.0 {
                        c.state = State::Off;
                        c.impulse = [0.0; 3];
                        changed = true;
                    } else if DVec3::new(pv.x, 0.0, pv.z).dot(c.dir) > 1e-9 {
                        c.state = State::Stick;
                        c.anchor = DVec3::new(c.point.x, c.anchor.y, c.point.z);
                        changed = true;
                    }
                }
                State::Off => {
                    c.impulse = [0.0; 3];
                    if c.point.y - c.anchor.y + h * pv.y < 0.0 {
                        c.state = State::Stick;
                        c.anchor = DVec3::new(c.point.x, c.anchor.y, c.point.z);
                        changed = true;
                    }
                }
            }
        }
        for (k, (rows, owner)) in self.rows.iter().enumerate() {
            match *owner {
                Owner::Joint(ji) => {
                    let Some(j) = self.joints.get_mut(ji) else { continue };
                    let Some([lo, hi]) = j.limits else { continue };
                    let r = j.rows() - 1;
                    let was = j.limit;
                    if j.limit != 0 {
                        if impulse(k, r) < 0.0 {
                            j.limit = 0;
                        }
                    } else {
                        let next = j.q + h * rate(rows, r, &vel);
                        if next < lo || next > hi {
                            j.limit = if next < lo { -1 } else { 1 };
                        }
                    }
                    if j.limit != was {
                        changed = true;
                        mark(&mut self.dirty, k);
                    }
                }
                Owner::Span(ri, si) => {
                    let Some(span) = self.ropes.get_mut(ri).and_then(|r| r.spans.get_mut(si)) else { continue };
                    let mu = impulse(k, 0);
                    if span.taut {
                        span.impulse = mu;
                        if mu > 0.0 {
                            span.taut = false;
                            span.impulse = 0.0;
                            changed = true;
                            mark(&mut self.dirty, k);
                        }
                    } else if (span.b - span.a).length() + h * rate(rows, 0, &vel) > span.free {
                        span.taut = true;
                        changed = true;
                        mark(&mut self.dirty, k);
                    }
                }
                Owner::Coupling(_) => {}
            }
        }
        changed
    }
}
