//! A joint with play: a pin loose in its bush, a ball in a worn socket (`kn-articulation`, `JointKind::Pin` and
//! `Socket`; plan 1.25, `docs/design/damage-wear-wear-faults.md` §2.4).
//!
//! The pin's centre moves freely while it is within the clearance `c` of the bush's, and is stopped at the wall: a
//! clearance joint of the contact kind (Flores, Ambrósio, Claro and Lankarani, *Kinematics and Dynamics of Multibody
//! Systems with Imperfect Joints*, 2008, ch. 3), its contact hard and without rebound, as a joint's stop is. So a load
//! that reverses crosses the clearance with nothing holding it and strikes the other wall: the knock is the momentum it
//! arrives with.
//!
//! **The wall as rows.** The wall's push acts from where the pin ends on it: `c n = d − s K n`, with `d` where the free
//! motion takes the pin's centre, `s` the push and `K` how the two bodies' anchors give to one ([`meets`]). A row along
//! that `n`, `c − n · r ≥ 0`, stops it there, though it crosses its whole clearance in a substep. The other rows of the
//! solve may turn it aside, so the wall on the far side and across are rows too: a square about the circle, turned each
//! substep to where the pin goes, whose corners stand `(√2 − 1) c` past it. They are speculative, as every stop is: one
//! pushes nothing until it is reached. With the row along `d` itself a pin with little play sat in the square's corner,
//! 0.41 of its clearance through the wall: a body pushed at its anchor gives more across the arm to its centre than
//! along it.
//!
//! **The projection knows the round wall** (`project.rs`). Where two loose pins hold one light part, each is taken aside by the other's push, which its square does not foresee, and it ended in the
//! square's corner every substep; and a loop shut beside it moved it out past a wall that was not pushing. A digger with both pins of its bucket's rocker loose was so parted, and its bucket
//! thrown 300 m, by 40 kN. So a pin found past its circle is brought back to it, to the place on it that is nearest, with the loops of its block ([`Part::loose_target`]).
//!
//! **Held as any loop joint is** (`held.rs`): the part of the last force that persisted acts through the free motion, so
//! a light rod pressed between heavy loads is not swung as if slack; each wall's row then takes back what its share no
//! longer needs.

use kn_articulation::JointKind;
use kn_body::Pose;
use kn_math::{DMat3, DVec3};

use crate::Scene;
use crate::part::Part;
use crate::rows::{Kind, NO_FAST, Owner, Row, Side};
use crate::view::View;

/// The force a row's impulse puts on its joint's child, per unit: along its child's side, or against its parent's.
fn on_child(row: &Row) -> DVec3 {
    match row.sides {
        [_, Side::Body { j, .. }, _] => j.lin,
        [Side::Body { j, .. }, _, _] => -j.lin,
        _ => DVec3::ZERO,
    }
}

/// Halvings of the push that brings a pin back to its wall: its place to a part in 10⁹.
const HALVINGS: usize = 30;

/// Where on its wall, `clearance` from the bush's centre, a pin ends that the free motion takes to `d`, past it, across
/// `axis`: the direction `n` of `(c + s K) n = d` at the push `s` that makes it a unit vector (`|n|` falls with `s`).
fn meets(d: DVec3, clearance: f64, axis: Option<DVec3>, gives: DMat3) -> Option<DVec3> {
    let across = |v: DVec3| axis.map_or(v, |a| v - a * v.dot(a));
    let k = [DVec3::X, DVec3::Y, DVec3::Z].map(|e| across(gives * across(e)));
    let place = |s: f64| {
        let [x, y, z] = k.map(|c| c * s);
        let m = DMat3::from_cols(x, y, z) + DMat3::from_diagonal(DVec3::splat(clearance));
        m.inverse() * d
    };
    // The push that would do if it gave the most it can along every way, doubled until it is enough.
    let trace = k.iter().zip([DVec3::X, DVec3::Y, DVec3::Z]).map(|(c, e)| c.dot(e)).sum::<f64>();
    if trace <= 0.0 {
        return d.try_normalize();
    }
    let (mut low, mut high) = (0.0, d.length() / trace);
    for _ in 0..HALVINGS {
        if place(high).length() <= 1.0 {
            break;
        }
        (low, high) = (high, 2.0 * high);
    }
    for _ in 0..HALVINGS {
        let mid = 0.5 * (low + high);
        if place(mid).length() > 1.0 {
            low = mid;
        } else {
            high = mid;
        }
    }
    place(high).try_normalize()
}

impl Scene<'_> {
    /// The rows of the loose joint `ji` between its two frames as they stand: four walls about a pin, six about a ball,
    /// and a pin's hold along its axis.
    pub(crate) fn loose_rows(&self, ji: usize, (fa, fb): (Pose, Pose), rows: &mut Vec<Row>) {
        let h = self.substep();
        let Some((j, clearance)) = self.joints.get(ji).and_then(|j| Some((j, j.desc.kind.clearance()?.value()))) else {
            return;
        };
        let (xa, xb) = (fa.position, fb.position);
        let gap = xb - xa;
        // Both sides are pushed at one point, as a contact's are: at each its own anchor, the play apart, a push across
        // the gap would be a couple nothing gives.
        let at = xa + gap * 0.5;
        let held = Self::held_loop(j);
        let row = |k: usize, kind: Kind, e: DVec3, c: f64| {
            let share = held.dot(e) * h;
            let lambda = if kind == Kind::Limit { kn_math::det::max(share, 0.0) } else { share };
            Row {
                sides: [
                    self.body_side(j.parent, -e, at, DVec3::ZERO),
                    self.body_side(j.child, e, at, DVec3::ZERO),
                    Side::Still,
                ],
                kind,
                owner: Owner::Loose { joint: ji, row: k },
                c,
                mass: 0.0,
                share: 1.0,
                fast: NO_FAST,
                lambda,
                held: lambda,
            }
        };
        // Where the free motion takes the pin's centre, from the bush's.
        let reached: DVec3 = [DVec3::X, DVec3::Y, DVec3::Z]
            .into_iter()
            .map(|e| {
                let r = row(0, Kind::Equality, e, gap.dot(e));
                e * (r.c + self.row_drift(&r, h) + h * self.moving(&r))
            })
            .sum();
        let axis = match j.desc.kind {
            JointKind::Pin { .. } => Some(fa.rotation * DVec3::X),
            _ => None,
        };
        let radial = |v: DVec3| axis.map_or(v, |a| v - a * v.dot(a));
        let d = radial(reached);
        let n = if d.length() > clearance {
            let gives = self.gives(j.parent, xa) + self.gives(j.child, xb);
            meets(d, clearance, axis, gives)
        } else {
            d.try_normalize()
        };
        let n = n
            .or_else(|| radial(gap).try_normalize())
            .unwrap_or_else(|| axis.map_or(DVec3::NEG_Y, |a| a.any_orthonormal_vector()));
        let across = match axis {
            Some(a) => vec![a.cross(n)],
            None => {
                let t = n.any_orthonormal_vector();
                vec![t, n.cross(t)]
            }
        };
        let walls = core::iter::once(n).chain(across).flat_map(|t| [-t, t]);
        for (k, e) in walls.enumerate() {
            rows.push(row(k, Kind::Limit, e, clearance + gap.dot(e)));
        }
        if let Some(a) = axis {
            rows.push(row(4, Kind::Equality, a, gap.dot(a)));
        }
    }

    /// How far a body's point `at` moves by a unit impulse there, held by nothing else: `1 / m + [r]ᵀ I⁻¹ [r]`.
    fn gives(&self, body: usize, at: DVec3) -> DMat3 {
        let Side::Body { tree, link, .. } = self.body_side(body, DVec3::ZERO, at, DVec3::ZERO) else {
            return DMat3::ZERO;
        };
        let Some(l) = self.trees.get(tree).and_then(|t| t.links.get(link)).filter(|l| l.mass > 0.0) else {
            return DMat3::ZERO;
        };
        let inverse = l.inertia.map(|i| if i > 0.0 { 1.0 / i } else { 0.0 });
        let arm = at - l.dyn_.at;
        let column = |e: DVec3| {
            let turn = l.pose.rotation * (l.pose.rotation.inverse() * arm.cross(e) * inverse);
            e / l.mass + turn.cross(arm)
        };
        DMat3::from_cols(column(DVec3::X), column(DVec3::Y), column(DVec3::Z))
    }

    /// A row's rate as its bodies' free motion left them.
    fn moving(&self, row: &Row) -> f64 {
        row.sides
            .iter()
            .map(|s| match *s {
                Side::Body { tree, link, j, .. } => {
                    self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| l.v.dot(j))
                }
                _ => 0.0,
            })
            .sum()
    }

    /// Keeps row `r` of the loose joint `joint`: the sum of its rows' impulses on the child, in world axes, as a loop
    /// joint's three linear ones are kept, its force before with them (`held.rs`).
    pub(crate) fn store_loose(&mut self, joint: usize, r: usize, row: &Row, h: f64) {
        let Some(j) = self.joints.get_mut(joint) else { return };
        if r == 0 {
            let step = j.lambda_step;
            for (before, last) in j.before.iter_mut().zip(&mut j.lambda).take(3) {
                *before = if step > 0.0 { *last / step } else { 0.0 };
                *last = 0.0;
            }
            j.lambda_step = h;
        }
        let push = on_child(row) * row.lambda;
        for (slot, part) in j.lambda.iter_mut().zip([push.x, push.y, push.z]) {
            *slot += part;
        }
    }
}

/// The share of the way out that a wall must lie along to be one that a pin past its circle is brought back from.
const FACES: f64 = 0.05;

impl Part<'_> {
    /// How the loose joint's child stands off its parent, across its axis where it has one, and its clearance.
    fn loose_gap(&self, joint: usize) -> Option<(DVec3, f64)> {
        let j = self.joints.get(joint)?;
        let parent = self.pose_of(j.parent);
        let gap =
            self.pose_of(j.child).transform_point(j.desc.anchor_child) - parent.transform_point(j.desc.anchor_parent);
        let across = if let JointKind::Pin { .. } = j.desc.kind {
            let axis = parent.rotation * (j.desc.frame_parent * DVec3::X);
            gap - axis * gap.dot(axis)
        } else {
            gap
        };
        Some((across, j.desc.kind.clearance()?.value()))
    }

    /// How far a loose joint's pin stands past its circle.
    pub(crate) fn loose_excess(&self, joint: usize) -> f64 {
        self.loose_gap(joint).map_or(0.0, |(gap, c)| kn_math::det::max(gap.length() - c, 0.0))
    }

    /// Where the wall `row` of a loose joint has its pin, if that stands past its circle: at the circle's nearest place, for the walls on its side.
    pub(crate) fn loose_target(&self, joint: usize, row: &Row) -> Option<f64> {
        let (gap, c) = self.loose_gap(joint)?;
        let lies = gap.dot(on_child(row)) / gap.length();
        (lies < -FACES).then_some(c + c * lies)
    }

    /// Where a loose joint's row stands now: how far its pin is from the wall, or off its place along its axis.
    pub(crate) fn loose_position(&self, joint: usize, row: &Row) -> Option<f64> {
        let j = self.joints.get(joint)?;
        let gap = self.pose_of(j.child).transform_point(j.desc.anchor_child)
            - self.pose_of(j.parent).transform_point(j.desc.anchor_parent);
        let along = gap.dot(on_child(row));
        match row.kind {
            Kind::Limit => Some(j.desc.kind.clearance()?.value() + along),
            _ => Some(along),
        }
    }
}
