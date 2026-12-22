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

use kn_articulation::JointPos;
use kn_body::Pose;
use kn_math::DVec3;
use kn_rope::Turned;

use crate::Scene;
use crate::part::Part;
use crate::rows::{Kind, NO_FAST, Owner, Row, Side};
use crate::view::View;

impl Scene<'_> {
    /// Brings every rope's free lengths up to the bodies' poses now (see `kn-rope`'s `Rope::advance`), before the
    /// substep's rows are built from them.
    pub(crate) fn advance_ropes(&mut self) {
        let (bodies, statics, trees) = (self.bodies, self.statics, &*self.trees);
        let pose = |b: usize| crate::pose_of(bodies, statics, trees, b);
        let h = self.substep();
        let turned = |b: usize| {
            let kn_body::Place::Link { tree, link } = bodies.get(b)?.place else { return None };
            let l = trees.get(tree)?.links.get(link)?;
            let (JointPos::Angle(angle), Some((_, desc))) = (l.q, l.joint) else { return None };
            Some(Turned { angle, axis: l.pose.rotation * (desc.frame_child * DVec3::X), reach: l.qd.length() * h })
        };
        for &ri in &self.lone.general_ropes {
            if let Some(rope) = self.ropes.get_mut(ri) {
                rope.advance_turning(pose, turned);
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
            let c = s.free - s.span.length();
            let mut row = Row {
                sides,
                kind: Kind::Rope { beta, gamma, slide: 0.0, reached: None, start: c },
                owner: Owner::Rope { rope: ri, segment: k },
                c,
                mass: 0.0,
                share: 1.0,
                fast: NO_FAST,
                lambda,
                held: 0.0,
            };
            // Where `C` stood at the substep's start: a side on a tree that holds forces is built where its free motion
            // has already taken it (`drift.rs`), so that motion's travel along the span is taken back, as an external
            // row's is (`external.rs`, `free_motion`). A lone side is built at the substep's start.
            let (travel, _, _) = self.free_motion(&row, h);
            if let Kind::Rope { start, .. } = &mut row.kind {
                *start = c - travel;
            }
            // A row on lone bodies alone gets no drift from `add_drift`, which adds it only to rows on a tree that holds
            // forces; but the packed solver moves a lone body by its free motion's drift all the same.
            if !crate::rows::row_trees(&row).into_iter().flatten().any(|t| self.holds(t)) {
                row.c += self.row_drift(&row, h);
            }
            rows.push(row);
        }
    }
}

impl Part<'_> {
    /// The position term of a rope span's row, `β c + (1 − β) δ`, read the same in both passes.
    ///
    /// Its position after the substep is `c + h J v` (`c` holding the drift, `drift.rs`), which the spring reads; its
    /// true rate of stretch is `(c + h J v − C₀) / h = J v + δ / h` with `δ = c − C₀`, `C₀` where it stood at the
    /// substep's start (`Kind::Rope`'s `start`), which the damper reads. On a lone body `δ` is its free motion's drift
    /// beyond `h v`: a body hanging at rest is moved from its start by `h v` plus that drift, so its rate `J v` reads
    /// `−g h / 2`, and on `J v` alone a 5 t load hanging at rest carried 35 kN of its 49 kN in the damper, its rope
    /// stretched a quarter of what it should. On a tree that holds forces, built at its free motion's end, `δ` is that
    /// motion's travel less `h J v_free`: taken from the free motion's end instead (#104), a turning drum's damper read
    /// only the change the solve made to the drum's rate, as if the rope were made fast to the drum's free motion; a
    /// drum winding against a made-fast end pulled with its spring alone, and a heavily damped rope two-blocked
    /// threw its drum back at five times the rate it came in.
    ///
    /// The relaxing pass reads the same, not the positions as they now stand (as a soft joint's spring is read in
    /// Box2D's relaxing pass; Catto, "Solver2D", 2024). Read there, the biased impulse, half the load's, was the
    /// spring's, and the rope stretched two thirds of what it should; with one equation in both passes the biased
    /// impulse is the whole load's and the stretch is exact. The rate `−g h / 2` is then kept, so a load hung from
    /// rest rings once about its stretch, by `g h / (2 ω)` at the rope's frequency `ω` (60 µm, 4 % of the tension, for
    /// 5 t on 4 m of 40 mm rope at 960 Hz).
    pub(crate) fn rope_target(&self, row: &Row, beta: f64) -> f64 {
        beta * row.c + (1.0 - beta) * (row.c - rope_start(row))
    }

    /// A rope span's impulse in the relaxing pass once the loop joints' projection has moved its ends, to `C₁`
    /// (`reached`): the spring and damper read where the bodies now stand, `h (k u₁ + c (u₁ − u₀) / h)` with
    /// `u = −C`, `u₀` at the substep's start, taken as it stands within the rope's bound (it only pulls), with no second implicit
    /// solve (`spikes/soil/RESULTS.md`, defect 2; #97). The relaxing pass's `C + h J v` (`rope_target`) cannot see a
    /// move made after it: a stiff rope (EA 20 MN) from a driven four-bar's coupler, its loop projected every substep,
    /// carried 0.4 to 0.9 % less than `k u` at the positions reached; read here it carries `k u` to rounding
    /// (`kn-physics` test `a_rope_on_a_driven_loop_carries_its_stretch`).
    /// With `β = h k / (h k + c)` and `γ = 1 / (h (h k + c))` (`kn-rope`, `Rope::soft`) this is
    /// `−(β C₁ + (1 − β)(C₁ − C₀)) / (h γ)`. `None` for a rigid rope (`γ = 0`), which keeps its equation.
    pub(crate) fn rope_reached(&self, row: &Row, h: f64) -> Option<f64> {
        let Kind::Rope { beta, gamma, reached: Some(c1), .. } = row.kind else { return None };
        if gamma <= 0.0 || h <= 0.0 {
            return None;
        }
        let pull = -(beta * c1 + (1.0 - beta) * (c1 - rope_start(row))) / (h * gamma);
        Some(kn_math::det::max(pull, 0.0))
    }

    /// Each rope span's two end bodies' poses before the loop joints are projected, by row (`None` for a still end).
    pub(crate) fn rope_ends(&mut self, rows: &[Row]) -> Vec<(usize, [Option<Pose>; 2])> {
        let statics = self.statics;
        let mut out = Vec::new();
        for (i, row) in rows.iter().enumerate() {
            if !matches!(row.kind, Kind::Rope { .. }) {
                continue;
            }
            let mut poses = [None; 2];
            for (slot, side) in poses.iter_mut().zip(&row.sides) {
                if let Side::Body { tree, link, body, .. } = *side {
                    if let Some(t) = self.trees.get_mut(tree) {
                        t.fresh_path(statics, link);
                    }
                    *slot = Some(self.pose_of(body));
                }
            }
            out.push((i, poses));
        }
        out
    }

    /// Writes into each rope span's row where its `C` stands once the projection has moved its ends, from their poses
    /// `before` it ([`Part::rope_ends`]) and as they stand now: each end is a point of its body (where the span met it
    /// when the row was built), carried by its body's move, so rope a rim pays out is not counted, only the bodies'
    /// move. The span's end points stand where the row's `C` was built; the free motion's move since is in `C + h J v`
    /// (`rope_target`), so `C₁ = C + h J v − u · (Δb − Δa)` to first order, `u` the span's direction.
    pub(crate) fn rope_moves(&mut self, rows: &mut [Row], before: &[(usize, [Option<Pose>; 2])]) {
        let h = self.substep();
        for &(i, poses) in before {
            let Some(&row) = rows.get(i) else { continue };
            let Owner::Rope { rope, segment } = row.owner else { continue };
            let Some(span) = self.ropes.get(rope).and_then(|r| r.segments.get(segment)).map(|s| s.span) else {
                continue;
            };
            let mut shift = [DVec3::ZERO; 2];
            for ((d, (side, was)), at) in shift.iter_mut().zip(row.sides.iter().zip(poses)).zip([span.a, span.b]) {
                if let (Side::Body { body, .. }, Some(was)) = (*side, was) {
                    // A body the projection left where it was moves its end by exactly nothing, not by rounding.
                    let now = self.pose_of(body);
                    if now != was {
                        *d = now.transform_point(was.inverse().transform_point(at)) - at;
                    }
                }
            }
            if shift == [DVec3::ZERO; 2] {
                continue;
            }
            let [da, db] = shift;
            let c1 = row.c + h * self.row_velocity(&row) - span.direction().dot(db - da);
            if let Some(Row { kind: Kind::Rope { reached, .. }, .. }) = rows.get_mut(i) {
                *reached = Some(c1);
            }
        }
    }
}

/// Where a rope span's `C` stood at the substep's start (`Kind::Rope`'s `start`).
fn rope_start(row: &Row) -> f64 {
    match row.kind {
        Kind::Rope { start, .. } => start,
        _ => row.c,
    }
}
