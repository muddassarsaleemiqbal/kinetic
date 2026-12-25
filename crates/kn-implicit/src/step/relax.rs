//! A deep contact's push moves its body but is not kept as speed past what would carry it more than the slop clear.
//! A contact's SPOOK row restores its overlap `g` at `4 / (h (1 + 4d))` (Lacoursière, "Ghosts and machines", 2007):
//! 107 /s at h = 1/240 s, d = 2. A body that starts (or is pulled, or put) well into a surface is pushed out at metres
//! a second, and kept as velocity that push throws it clear once the contact lets go (#101). The split impulse (Catto,
//! "Solver2D", 2024, Box2D v3's solve and relax stages; Bullet's split impulse, which it applies only past a
//! penetration threshold) moves the body with the push and keeps the velocity solved without it.
//!
//! Only the separating speed a push gives is taken out, and only where it would lift the body more than the slop:
//! a body leaving a surface at `v` rises `v² / 2g` before gravity stops it, so a contact deeper than the slop keeps at
//! most `√(2 g slop)` of separating speed from its push (0.099 m/s for 0.5 mm). A loaded contact resting deep in its
//! own compliance does not separate, and a contact within the slop pushes little, so either is solved as before.
//!
//! The system is linear in its right side, so the velocity without that speed is one more solve with the factor the
//! last pass left: `x' = x + A⁻¹ Δb`, where `Δb` lowers each such contact's normal row's right side by the speed to
//! take out (a stiff row's rate follows its right side, its impulse taking up the rest). The articulated bodies move
//! by `x` and keep `x'`.

use kn_math::DVec3;

use super::assemble::{Footing, contact_rows, six};
use crate::rows::{State, Unit};
use crate::solver::Solver;

/// The overlap a contact may hold before its push is moved by and not kept, m: the pair sweeps' slop
/// (`pair.rs`), and the depth past which the check starts a contact pressing (`check.rs`).
const SLOP: f64 = 5e-4;

impl Solver {
    /// Takes deep contacts' separating push out of `x`'s velocities, keeping each articulated body's difference in
    /// `scratch.push` for the move. Leaves `x` as it is and `scratch.push` empty when no contact is that deep.
    pub(super) fn relax_deep_contacts(&mut self, free: &[(DVec3, DVec3)], x: &mut [f64]) {
        self.scratch.push.clear();
        if self.pattern.unknowns == 0 {
            return;
        }
        self.give_up_pushes(x);
        let s = self.settings;
        let ups = 1.0 / (1.0 + 4.0 * s.eases() / s.step);
        let mut dx = core::mem::take(&mut self.scratch.dx);
        dx.clear();
        dx.resize(self.pattern.unknowns, 0.0);
        let mut deep = 0_u64;
        let k = 4.0 / s.step * ups;
        let keep = (2.0 * s.gravity.length() * SLOP).sqrt();
        for c in &self.contacts {
            let g = c.point.y - c.anchor.y;
            if c.state == State::Off || g >= -SLOP {
                continue;
            }
            let Some(b) = self.bodies.get(c.body) else { continue };
            let Some(&o) = self.group_of.get(c.body).copied().flatten().and_then(|i| self.pattern.offset.get(i)) else {
                continue;
            };
            let ([row, ..], _) = contact_rows(c, &Footing::new(b, &s));
            let (v, w) = self.velocity(c.body, x);
            // The push beyond the slop, `k (−g − slop)`, and of it the separating speed past what may be kept.
            let out = (k * (-g - SLOP)).min(row.rate(&six(v, w)) - keep);
            if out <= 0.0 {
                continue;
            }
            let scale = -out / row.sigma;
            if let Some(dst) = dx.get_mut(o..o + 6) {
                for (at, j) in row.at.into_iter().zip(row.j) {
                    if let Some(d) = dst.get_mut(at) {
                        *d += j * scale;
                    }
                }
                deep += 1;
            }
        }
        deep += self.let_units_go(&mut dx, |unit, put| unit.let_go(free, put));
        kn_math::profile::count("implicit: deep contacts relaxed", deep);
        if deep > 0 {
            self.factor.solve(&self.pattern, &mut dx);
            let mut push = core::mem::take(&mut self.scratch.push);
            push.extend((0..self.bodies.len()).map(|i| {
                let (dv, dw) = self.velocity(i, &dx);
                (-dv, -dw)
            }));
            for (xi, d) in x.iter_mut().zip(&dx) {
                *xi += *d;
            }
            self.scratch.push = push;
            if !self.units.is_empty() {
                let mut vel = core::mem::take(&mut self.scratch.check_vel);
                self.settle_units(x, &mut vel);
                self.scratch.check_vel = vel;
            }
        }
        self.scratch.dx = dx;
    }

    /// Takes the pushes of external rows that got nowhere out of `x`: their bodies neither keep them nor are moved by them.
    fn give_up_pushes(&mut self, x: &mut [f64]) {
        if self.units.is_empty() {
            return;
        }
        let mut now = core::mem::take(&mut self.scratch.check_vel);
        now.clear();
        now.extend((0..self.bodies.len()).map(|i| self.velocity(i, x)));
        let mut dx = core::mem::take(&mut self.scratch.dx);
        dx.clear();
        dx.resize(self.pattern.unknowns, 0.0);
        if self.let_units_go(&mut dx, |unit, put| unit.give_up(&now, put)) > 0 {
            self.factor.solve(&self.pattern, &mut dx);
            for (xi, d) in x.iter_mut().zip(&dx) {
                *xi += *d;
            }
            self.settle_units(x, &mut now);
        }
        self.scratch.dx = dx;
        self.scratch.check_vel = now;
    }

    /// Every external row's impulse and rate at the velocities in `x`, laid out in `vel`.
    pub(super) fn settle_units(&mut self, x: &[f64], vel: &mut Vec<(DVec3, DVec3)>) {
        vel.clear();
        vel.extend((0..self.bodies.len()).map(|i| self.velocity(i, x)));
        for unit in &self.units {
            unit.settle(&mut self.given, vel);
        }
    }

    /// Takes what `lets` hands out of the external rows' pushes ([`crate::Law::push`]) out of the right side, its change `dx`; how many rows
    /// had one.
    fn let_units_go(
        &mut self,
        dx: &mut [f64],
        mut lets: impl FnMut(&mut Unit, &mut dyn FnMut(&Unit, usize, f64)) -> bool,
    ) -> u64 {
        let first = self.pattern.dims.len() - self.rows.len();
        let (offset, group_of) = (&self.pattern.offset, &self.group_of);
        let mut count = 0;
        for unit in &mut self.units {
            let went = lets(unit, &mut |unit: &Unit, r, by| {
                if let Some(k) = unit.group {
                    if let Some(d) = offset.get(first + k).and_then(|o| dx.get_mut(o + r)) {
                        *d += by;
                    }
                } else if let Some((&b, j)) = unit.base.bodies.first().zip(unit.base.jac.get(r).and_then(|j| j.first()))
                    && let Some(&o) = group_of.get(b).copied().flatten().and_then(|g| offset.get(g))
                    && let Some(dst) = dx.get_mut(o..o + 6)
                {
                    let push = by / unit.give(r);
                    dst.iter_mut().zip(j).for_each(|(d, j)| *d += j * push);
                }
            });
            count += u64::from(went);
        }
        count
    }
}
