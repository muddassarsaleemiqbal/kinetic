//! The world's contacts as the machine solver takes them: each point a normal row that only pushes and a pair of friction rows
//! on its Coulomb circle, `μ` times what the normal gives in the same step, in one system with the joints. A point against the
//! ground, or anything that stands still, is on one body and folds into its block; one between two moving bodies is a row group.
//!
//! A point apart by `s` may close it in the step and no more. One in each other gives like a stiff spring, a tenth of a
//! millimetre under the whole weight of what stands on it, which shares a load among more points than it takes to hold it,
//! and is drawn out as the solver draws a joint together (SPOOK), at no more than [`OUT`]: the push is a speed the bodies keep, and
//! that much carries them half a millimetre (`kn-implicit`, `step/relax.rs`). A point that sticks is drawn back to where it
//! began to (`anchors.rs`).

use kn_body::Place;
use kn_contact::{shared_point, tangents};
use kn_implicit::{External, Given, Grip, Law, Side};
use kn_math::{DVec3, det};

use super::{Built, Island, Seats, World};

/// The most speed an overlap is pushed out with, m/s.
const OUT: f64 = 0.1;
/// How far a contact gives under the whole weight that may stand on it, m.
const GIVES: f64 = 1e-4;
/// The share of an overlap, and of a sticking point's slip, taken out each step (`kn-implicit`'s own at its relaxation of two
/// steps).
const SHARE: f64 = 4.0 / 9.0;

/// How far two links of one tree may sit in each other, as they were built, m (`kn-constraint`, `view.rs`, `SELF_FIT`).
const SELF_FIT: f64 = 1e-3;

impl World {
    /// Adds the rows of every contact point on `built` to `rows`, for a step of `h`: three a point, in the points' order.
    pub(super) fn lend_touches(&self, built: &Island, seats: &Seats, h: f64, rows: &mut Vec<External>) {
        for pair in built.touches.iter().filter_map(|&i| self.contacts.pairs().get(i)) {
            let points = self.contacts.points_of(pair);
            let (qa, qb) = (self.pose_of(pair.a), self.pose_of(pair.b));
            let weight = det::min(self.weight_of(pair.a), self.weight_of(pair.b));
            let soft = SHARE * GIVES / (det::max(weight, 1e-3) * h * h);
            let fit = if self.one_tree(pair.a, pair.b) { SELF_FIT } else { 0.0 };
            for p in points {
                let n = p.normal;
                let (ra, rb) = p.arms(qa.rotation, qb.rotation);
                let (xa, xb) = (qa.position + ra, qb.position + rb);
                let s = (xb - xa).dot(n);
                let at = xa + (xb - xa) * shared_point(p.round);
                let sides = |along: DVec3| {
                    let side = |body: usize, force: DVec3| {
                        let seat = seats.seat(body)?;
                        Some(Side::Body { body: seat.body, force, moment: (at - self.centre_of(body)).cross(force) })
                    };
                    [side(pair.a, -along), side(pair.b, along), None]
                };
                let gap = s + fit;
                let target = if gap > 0.0 { -gap / h } else { det::min(-SHARE * gap / h, OUT) };
                let normal = rows.len();
                let was = |impulse: f64, bound: bool| Given { impulse, rate: 0.0, bound };
                rows.push(External {
                    sides: sides(n),
                    law: Law { soft, target, least: 0.0, most: f64::INFINITY, ..Law::default() },
                    partner: None,
                    was: was(p.lambda_n, p.lambda_n <= 0.0 && gap > 0.0),
                });
                let slid = if p.anchored && p.round == [0.0; 2] {
                    qb.transform_point(p.stick[1]) - qa.transform_point(p.stick[0])
                } else {
                    DVec3::ZERO
                };
                let slides = det::hypot(p.lambda_t[0], p.lambda_t[1]) >= p.friction * p.lambda_n * (1.0 - 1e-6);
                for (k, t) in tangents(n).into_iter().enumerate() {
                    let back = kn_math::det::clamp(-SHARE * slid.dot(t) / h, -OUT, OUT);
                    let impulse = p.lambda_t.get(k).copied().unwrap_or(0.0);
                    rows.push(External {
                        sides: sides(t),
                        law: Law {
                            target: back,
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
            let (Some(island), Some(next)) = (built.islands.get(seat.island), next.get_mut(seat.island)) else {
                continue;
            };
            for p in run {
                let [n, t1, t2] = [0, 1, 2].map(|k| island.solver.external(*next + k).impulse);
                (p.lambda_n, p.lambda_t, p.blow) = (n, [t1, t2], 0.0);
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

    /// The weight of all that hangs together with `body`, N; infinite for one that stands still.
    fn weight_of(&self, body: usize) -> f64 {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => {
                let mass: f64 = self.trees.get(tree).map_or(0.0, |t| t.links.iter().map(|l| l.mass).sum());
                mass * det::max(self.settings.gravity.length(), 1.0)
            }
            _ => f64::INFINITY,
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
