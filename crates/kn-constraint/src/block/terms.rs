//! What each row of a block asks of its solve: its rate, its bounds and its give, by its kind.

use super::{Block, beyond, is_tied};
use crate::part::Part;
use crate::rows::{CONTACT_DAMPING, Kind, Owner, Row, Side, Slid, contact_hertz};
use crate::solve::{Soft, speculative};
use crate::view::View;

/// How many times the rate that would bring it to its stop in a substep a joint may have once the positions are moved, where it
/// did not push on the stop and stands clear of it: as good as any.
const CLEAR: f64 = 1e3;
/// A row's terms for one solve: `w = r + Σ A x + soft x`, and the bounds on its impulse `x`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Terms {
    pub(crate) r: f64,
    pub(crate) lo: f64,
    pub(crate) hi: f64,
    /// A rope span's or a compliant external row's compliance `γ`, added to its diagonal (0 for a rigid row).
    pub(crate) soft: f64,
}

impl Part<'_> {
    /// A row's diagonal `J M⁻¹ Jᵀ` with each body it acts on taken as free, on its own rigid mass and inertia: what the
    /// row's diagonal would be if no joint of its trees held them. The trees' joints only add inertia to what a
    /// row moves (Rayleigh's theorem on constraints; Meirovitch, *Fundamentals of Vibrations*, 2001, section 7.14),
    /// so this is never below the row's diagonal in `A`. A row on a joint's coordinates (a limit, dry friction, a
    /// coupling) moves only the tree's own coordinates, and has its diagonal in `A` instead (0 here).
    pub(super) fn free_diagonal(&self, row: &Row) -> f64 {
        row.sides
            .iter()
            .map(|s| match *s {
                Side::Body { tree, link, j, .. } => {
                    self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| {
                        let local = l.pose.rotation.inverse() * j.ang;
                        let turn = |x: f64, i: f64| if i > 0.0 { x * x / i } else { 0.0 };
                        let lin = if l.mass > 0.0 { j.lin.length_squared() / l.mass } else { 0.0 };
                        lin + turn(local.x, l.inertia.x) + turn(local.y, l.inertia.y) + turn(local.z, l.inertia.z)
                    })
                }
                Side::Dof { .. } | Side::Still => 0.0,
            })
            .sum()
    }

    /// A row's terms for this solve, from its kind, its velocity now and its impulse so far.
    pub(super) fn terms(&mut self, row: &Row, h: f64, relaxing: bool) -> Terms {
        let v = self.row_velocity(row);
        self.terms_at(row, h, v, relaxing)
    }

    /// Where a stop's row stands for this solve: as built, with its drift, while biased (`c + h J v` is where the move
    /// takes it); while relaxing, for a stop that pushed or now overlaps, where the positions now are, after the move
    /// and the projection, as a contact's row reads its separation then (`solve.rs`). Read as built, a stop the free
    /// motion had carried past by `Δr` with its rate grown to `u` kept the rate `u − Δr / h` that the move needed to
    /// land on it, `u / 2` outward under a steady load: a slider on its stop under a centripetal load ended each
    /// substep on the stop still moving out, and a free pair spinning on it gained 0.0217 J at once (the round 19
    /// review, finding 1). Such a stop then allows no rate past it. A stop that did not push and stands clear keeps its
    /// answer: read where it now stands it would allow only what closes its gap in a substep, and braked a joint a
    /// substep early, 38.6 m/s to 2.2 m/s, short of a stop it would not reach (the round 19 review's finding 6 rig). Nor
    /// does that answer hold where a stiff spring turns the joint round within the substep: a slide that the free motion
    /// had carried past its stop and the spring back to 42 mm from it was allowed no rate, and its stop held it there
    /// against the spring through the next substep (decisions §1301). So a clear stop stays out of it ([`CLEAR`]).
    pub(crate) fn stop_gap(&self, row: &Row, relaxing: bool) -> f64 {
        match self.row_position(row) {
            Some(p) if relaxing && (row.lambda > 0.0 || p < 0.0) => p,
            Some(p) if relaxing && matches!(row.owner, Owner::Limit { .. }) => CLEAR * p,
            _ => row.c,
        }
    }

    /// A row's rate along its joints' coordinates at the free motion's end.
    fn free_rate(&self, row: &Row) -> f64 {
        let rate = |side: &Side| match *side {
            Side::Dof { tree, link, j } => {
                self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| l.rk.qd_free.dot(j))
            }
            _ => 0.0,
        };
        row.sides.iter().map(rate).sum()
    }

    /// A row's terms for this solve at its velocity now, `v`.
    pub(super) fn terms_at(&self, row: &Row, h: f64, v: f64, relaxing: bool) -> Terms {
        let rigid = |r: f64, lo: f64, hi: f64| Terms { r, lo, hi, soft: 0.0 };
        match row.kind {
            // Rigid: its position is projected exactly after each substep instead (see `Scene::project`).
            Kind::Equality => rigid(v, f64::NEG_INFINITY, f64::INFINITY),
            // A hard stop: rigid, closing a gap at most to zero; an overlap is projected out (`Scene::project`).
            Kind::Limit => rigid(v + kn_math::det::max(self.stop_gap(row, relaxing), 0.0) / h, 0.0, f64::INFINITY),
            Kind::Bounded { max, slid } => {
                let most = if slid == Slid::Now && !relaxing { 0.5 * max } else { max };
                rigid(v, -most, most)
            }
            // A contact's normal on a lone body a rope holds: its soft step (`solve/contact.rs`) as a compliance, `γ =
            // A_ii i / m` with `m` and `i` its mass and impulse scales (the fixed point of Catto's update, `Δλ = −m (J v
            // + b) / A_ii − i λ`, is `J v + b + γ λ = 0`), here relative to its diagonal, which `solve_blocks` scales.
            Kind::Normal { tied: true, push, .. } => {
                let s = if relaxing { self.gap(&row.kind) } else { row.c };
                let soft = Soft::new(contact_hertz(h, self.contact_scale()), CONTACT_DAMPING, h);
                let (b, soft) = speculative(s, h, !relaxing, (soft, push));
                let relative = if soft.mass_scale > 0.0 { soft.impulse_scale / soft.mass_scale } else { 0.0 };
                Terms { r: v + b, lo: 0.0, hi: f64::INFINITY, soft: relative }
            }
            Kind::Normal { .. } | Kind::Friction { .. } => rigid(v, 0.0, 0.0),
            // A spring-damper, the same in both passes (`ropes.rs`, `Part::rope_target`), but for a span the loop
            // joints' projection moved, which takes its pull where it now stands while relaxing (`Part::rope_reached`).
            Kind::Rope { beta, gamma, .. } => match self.rope_reached(row, h).filter(|_| relaxing) {
                Some(pull) => rigid(v, pull, pull),
                None => Terms { r: v + self.rope_target(row, beta) / h, lo: 0.0, hi: f64::INFINITY, soft: gamma },
            },
            Kind::External { kind, start, was, curve, spring, gives, turns, saturated, mean, whole, .. } => {
                let spring = spring.filter(|_| relaxing);
                let held = if h > 0.0 { row.held / h } else { 0.0 };
                let at = crate::external::At {
                    c: row.c,
                    start,
                    was,
                    curve,
                    spring,
                    held,
                    gives,
                    turns,
                    saturated,
                    mean,
                    whole,
                };
                crate::external::external_terms(kind, at, row.lambda, h, v, relaxing)
            }
            // A damper about its target rate, the same in both passes; its compliance across the coupling's rows is
            // added where its block is solved (`Part::compliance_across`).
            Kind::Compliant { compliance, target, .. } => {
                Terms { r: v - target, lo: f64::NEG_INFINITY, hi: f64::INFINITY, soft: compliance }
            }
        }
    }

    /// A block's rows' terms, in its order. A tied normal's compliance is relative to its diagonal (`terms_at`).
    ///
    /// While biased, a loop's or a ratio coupling's row that shares its block with an external row is closed where the
    /// positions will be, `c + h J v = 0`, not in its rates alone. Left to the projection, what the free motion had opened
    /// was taken back from bodies whose springs, clutches and tyres had been solved without it, a steady push every
    /// substep: the wheels of an axle driven against stuck tyres kept a rate of 0.03 rad/s standing still, and their
    /// rolling resistance pushed against that. Such a block is always solved again while relaxing, which takes the rate
    /// back; a block of loops alone keeps its biased answer there, and its rows in their rates. A joint's stop and its
    /// friction are read so too, for the same reason: a spring pressing a joint onto its stop solved for a place some
    /// millimetres off it, where the projection then did not leave it, and a stiff one threw it (decisions §865).
    pub(crate) fn block_terms(&mut self, rows: &[Row], block: &Block, h: f64, relaxing: bool) -> Vec<Terms> {
        let mut terms = if block.spans.is_empty() {
            let none = Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 };
            block.rows.iter().map(|&i| rows.get(i).map_or(none, |row| self.terms(row, h, relaxing))).collect()
        } else {
            self.span_terms(rows, block, h, relaxing)
        };
        let closes = !relaxing && h > 0.0 && block.has_external(rows);
        let places = closes && block.has_stiff(rows, h);
        let rubs = closes && block.has_turning(rows, h);
        for ((k, &ri), t) in block.rows.iter().enumerate().zip(terms.iter_mut()) {
            let Some(row) = rows.get(ri) else { continue };
            if is_tied(row) {
                t.soft *= block.entry(k, k);
            }
            if !closes {
                continue;
            }
            // How far the free motion has taken its joint, beside the `h J v` it left it with.
            let strayed = || self.coordinate_travel(row).map_or(0.0, |went| went - h * self.free_rate(row));
            match (row.kind, row.owner) {
                // Not what stood open before it: a linkage drawn straight, its loop 5 mm short, has no motion that shuts it,
                // and was turned at 640 rad/s to (decisions §1300).
                (Kind::Equality, _) => t.r += beyond(row.c, self.stood_open(row)) / h,
                // A stop's gap closed where the positions will be, a real overlap alone left to the projection.
                (Kind::Limit, _) if places && row.c < 0.0 => {
                    t.r += kn_math::det::min(kn_math::det::max(row.c, strayed()), 0.0) / h
                }
                (Kind::Bounded { .. }, Owner::JointFriction { .. }) if rubs => t.r += strayed() / h,
                _ => {}
            }
        }
        terms
    }
}
