//! Ropes in the solve (`kn-rope`): each straight span between two nodes is one row on the bodies at its ends,
//! one-sided (a rope pulls and never pushes) and soft by the rope's own stretch.
//!
//! A span from tangent point `a` on body A to `b` on body B, with unit direction `u = (b − a) / |b − a|`, has
//! position `C = L₀ − |b − a|` (its free length minus its length: positive while slack) and rate
//! `Ċ = −u · (v_B(b) − v_A(a))`, the bodies' velocities at the tangent points as material points of each body. A rim
//! that turns moves its tangent point's material along the rope, which is the rope it pays out or takes in; the
//! rope's own bookkeeping keeps `L₀` in step with that (`kn-rope`, `rope.rs`). Its impulse pulls A towards B at `a`
//! and B towards A at `b`. The machine's tree sees only the rows at the rims and the hook, whatever the rope's
//! length, instead of every link of a chain whose impulses each ran up the tree to its root.

use kn_math::DVec3;

use crate::Scene;
use crate::part::Part;
use crate::rows::{Kind, NO_FAST, Owner, Row};
use crate::view::View;

impl Scene<'_> {
    /// Brings every rope's free lengths up to the bodies' poses now (see `kn-rope`'s `Rope::advance`), before the
    /// substep's rows are built from them.
    pub(crate) fn advance_ropes(&mut self) {
        let (bodies, statics, trees) = (self.bodies, self.statics, &*self.trees);
        let pose = |b: usize| crate::pose_of(bodies, statics, trees, b);
        for &ri in &self.lone.general_ropes {
            if let Some(rope) = self.ropes.get_mut(ri) {
                rope.advance(pose);
            }
        }
    }

    /// Rope `ri`'s rows: one a span, its kept impulse rescaled to this substep.
    pub(crate) fn rope_rows(&self, ri: usize, rows: &mut Vec<Row>) {
        let Some(rope) = self.ropes.get(ri) else { return };
        let h = self.substep();
        for (k, s) in rope.segments.iter().enumerate() {
            let Some((a, b)) = rope.ends(k) else { continue };
            let u = s.span.direction();
            let sides = [
                self.body_side(a, u, s.span.a, DVec3::ZERO),
                self.body_side(b, -u, s.span.b, DVec3::ZERO),
                crate::rows::Side::Still,
            ];
            let (beta, gamma) = rope.soft(k, h);
            // Its tension is not held through the free motion (`held.rs`): held, a sheave between two spans was spun
            // up by the last substep's tensions and its rows fought it, and a 5 t load fell through its rope.
            let lambda = if s.lambda_step > 0.0 { s.lambda * h / s.lambda_step } else { 0.0 };
            rows.push(Row {
                sides,
                kind: Kind::Rope { beta, gamma, slide: 0.0 },
                owner: Owner::Rope { rope: ri, segment: k },
                c: s.free - s.span.length(),
                mass: 0.0,
                fast: NO_FAST,
                lambda,
                held: 0.0,
            });
        }
    }
}

impl Part<'_> {
    /// The position term of a rope span's row, `β c + (1 − β) δ`, read the same in both passes.
    ///
    /// The drift `δ` (`drift.rs`) is how far the bodies move over the substep beyond `h J v` reads: a body hanging at
    /// rest is moved from its start by `h v` plus its free motion's drift, so its rate `J v` reads `−g h / 2`. Its
    /// position after the substep is `c + h J v`, `c` holding the drift, which the spring reads; its true rate of
    /// stretch is `J v + δ / h`, which the damper reads: on `J v` alone a 5 t load hanging at rest carried 35 kN of
    /// its 49 kN in the damper, and its rope stretched a quarter of what it should.
    ///
    /// The relaxing pass reads the same, not the positions as they now stand (as a soft joint's spring is read in
    /// Box2D's relaxing pass; Catto, "Solver2D", 2024). Read there, the biased impulse, half the load's, was the
    /// spring's, and the rope stretched two thirds of what it should; with one equation in both passes the biased
    /// impulse is the whole load's and the stretch is exact. The rate `−g h / 2` is then kept, so a load hung from
    /// rest rings once about its stretch, by `g h / (2 ω)` at the rope's frequency `ω` (60 µm, 4 % of the tension, for
    /// 5 t on 4 m of 40 mm rope at 960 Hz).
    pub(crate) fn rope_target(&self, row: &Row, beta: f64) -> f64 {
        let Owner::Rope { rope, segment } = row.owner else { return beta * row.c };
        let built =
            self.ropes.get(rope).and_then(|r| r.segments.get(segment)).map_or(row.c, |s| s.free - s.span.length());
        beta * row.c + (1.0 - beta) * (row.c - built)
    }
}
