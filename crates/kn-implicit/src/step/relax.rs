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

use super::assemble::{Footing, contact_rows, six};
use crate::rows::State;
use crate::solver::Solver;

/// The overlap a contact may hold before its push is moved by and not kept, m: the pair sweeps' slop
/// (`pair.rs`), and the depth past which the check starts a contact pressing (`check.rs`).
const SLOP: f64 = 5e-4;

impl Solver {
    /// Takes deep contacts' separating push out of `x`'s velocities, keeping each articulated body's difference in
    /// `scratch.push` for the move. Leaves `x` as it is and `scratch.push` empty when no contact is that deep.
    pub(super) fn relax_deep_contacts(&mut self, x: &mut [f64]) {
        self.scratch.push.clear();
        if self.pattern.unknowns == 0 {
            return;
        }
        let s = self.settings;
        let ups = 1.0 / (1.0 + 4.0 * s.relax);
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
        }
        self.scratch.dx = dx;
    }
}
