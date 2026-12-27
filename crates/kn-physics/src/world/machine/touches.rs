//! The world's contacts as the machine solver takes them: each point a normal row that only pushes and a pair of friction rows
//! on its Coulomb circle, `μ` times what the normal gives in the same step, in one system with the joints. A point against the
//! ground, or anything that stands still, is on one body and folds into its block; one between two moving bodies is a row group.
//!
//! A point apart by `s` may close it in the step and no more. One in each other is drawn out as the solver draws a joint
//! together (SPOOK), as fast as its bodies may be ([`MAX_PUSH`]), and one that sticks is drawn back to where it began to
//! (`anchors.rs`); the bodies are moved by that and do not keep it ([`kn_implicit::Law`], `push`).

use kn_body::Place;
use kn_contact::{shared_point, tangents};
use kn_implicit::{External, Given, Grip, Law, Side};
use kn_math::{DVec3, det};

use super::{Built, Seats, World};

/// The fastest an overlap is drawn out where its bodies have no speed of their own for it, m/s (`kn-constraint`'s own).
const MAX_PUSH: f64 = 3.0;
/// The share of an overlap, and of a sticking point's slip, taken out each step (`kn-implicit`'s own at its relaxation of two
/// steps).
const SHARE: f64 = 4.0 / 9.0;

/// How far two links of one tree may sit in each other, as they were built, m (`kn-constraint`, `view.rs`, `SELF_FIT`).
const SELF_FIT: f64 = 1e-3;

impl World {
    /// Adds the rows of every contact point of the pairs `touches` to `rows`, for a step of `h`: three a point, in the points' order.
    pub(super) fn lend_touches(&self, touches: &[usize], seats: &Seats, h: f64, rows: &mut Vec<External>) {
        for pair in touches.iter().filter_map(|&i| self.contacts.pairs().get(i)) {
            let points = self.contacts.points_of(pair);
            let (qa, qb) = (self.pose_of(pair.a), self.pose_of(pair.b));
            let cap = |b: usize| self.bodies.get(b).and_then(|e| e.push_out).unwrap_or(MAX_PUSH);
            let most = det::min(cap(pair.a), cap(pair.b));
            let fit = if self.one_tree(pair.a, pair.b) { SELF_FIT } else { 0.0 };
            for p in points {
                let n = p.normal;
                let (ra, rb) = p.arms(qa.rotation, qb.rotation);
                let (xa, xb) = (qa.position + ra, qb.position + rb);
                let s = (xb - xa).dot(n);
                // Each side's own point, moved to one level along the normal (`kn_contact::shared_point`): since the contact was found the one
                // may have slid along the other.
                let share = shared_point(p.round);
                let (level_a, level_b) = (xa + n * (s * share), xb - n * (s * (1.0 - share)));
                let sides = |along: DVec3| {
                    let side = |body: usize, at: DVec3, force: DVec3| {
                        let seat = seats.seat(body)?;
                        Some(Side::Body { body: seat.body, force, moment: (at - self.centre_of(body)).cross(force) })
                    };
                    [side(pair.a, level_a, -along), side(pair.b, level_b, along), None]
                };
                let gap = s + fit;
                let (target, push) = if gap > 0.0 { (-gap / h, 0.0) } else { (0.0, det::min(-SHARE * gap / h, most)) };
                let normal = rows.len();
                // Only what the step before it gave too is looked for again: a blow is over. A gram on a turntable of 25 t that stopped it had
                // the blow handed on as a load, and sent it back three times as fast.
                let steady = 1.0 - p.blow;
                let was = |impulse: f64, bound: bool| Given { impulse, rate: 0.0, bound };
                rows.push(External {
                    sides: sides(n),
                    law: Law { target, push, least: 0.0, most: f64::INFINITY, ..Law::default() },
                    partner: None,
                    was: was(p.lambda_n * steady, p.lambda_n <= 0.0 && gap > 0.0),
                });
                let slid = if p.anchored && p.round == [0.0; 2] {
                    qb.transform_point(p.stick[1]) - qa.transform_point(p.stick[0])
                } else {
                    DVec3::ZERO
                };
                let slides = det::hypot(p.lambda_t[0], p.lambda_t[1]) >= p.friction * p.lambda_n * (1.0 - 1e-3);
                for (k, t) in tangents(n).into_iter().enumerate() {
                    let back = kn_math::det::clamp(-SHARE * slid.dot(t) / h, -most, most);
                    let impulse = p.lambda_t.get(k).copied().unwrap_or(0.0) * steady;
                    rows.push(External {
                        sides: sides(t),
                        law: Law {
                            push: back,
                            grip: Some(Grip { normal, mu: p.friction, hold: 0.0 }),
                            ..Law::default()
                        },
                        partner: Some(normal + 2 - k),
                        was: was(impulse, slides),
                    });
                }
            }
        }
    }

    /// Keeps in every contact point what the solver gave it, its rows after its machine's external ones.
    pub(super) fn keep_touches(&mut self, built: &Built) {
        let mut next: Vec<usize> = built.islands.iter().map(|i| i.own.len()).collect();
        for (pair, run) in self.contacts.runs_mut() {
            // Between two that sleep they stand as they were.
            let Some(seat) = built.seats.seat(pair.a).or_else(|| built.seats.seat(pair.b)) else { continue };
            let (Some(island), Some(next)) =
                (built.islands.get(seat.island).filter(|i| !i.out), next.get_mut(seat.island))
            else {
                continue;
            };
            for p in run {
                let [n, t1, t2] = [0, 1, 2].map(|k| island.works.external(*next + k).impulse);
                p.blow = if n == 0.0 { 0.0 } else { 1.0 - kn_constraint::persisted(n * p.lambda_n, n * n) };
                (p.lambda_n, p.lambda_t, p.mean) = (n, [t1, t2], kn_contact::Mean::NONE);
                *next += 3;
            }
        }
    }

    /// Where the model body that `body` rides has its centre, world.
    fn centre_of(&self, body: usize) -> DVec3 {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, link }) => {
                self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(DVec3::ZERO, |l| l.pose.position)
            }
            _ => self.pose_of(body).position,
        }
    }

    /// Whether two bodies are links of one tree.
    fn one_tree(&self, a: usize, b: usize) -> bool {
        let tree = |i: usize| match self.bodies.get(i).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => Some(tree),
            _ => None,
        };
        tree(a).is_some() && tree(a) == tree(b)
    }
}
