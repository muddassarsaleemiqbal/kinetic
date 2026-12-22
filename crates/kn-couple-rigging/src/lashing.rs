//! A web lashing over a load on a deck: a strap from an anchor over the load's edges to another, drawn tight by a ratchet.
//!
//! - **It presses the load down** and holds it only by the friction that gives, unless it leans against the way the load goes. A load of weight `m g`
//!   on friction `μ` with straps pulling down by `F` in all stays under a braking of `a` while `m a ≤ μ (m g + F)` (EN 12195-1's friction
//!   lashing).
//! - **Friction at each edge** keeps what the ratchet pulls from reaching the far side: the strap slips over an edge it turns by `β` only once one side pulls
//!   more than `e^(μ β)` times the other (Euler and Eytelwein). EN 12195-1:2003 reckons with half the pull on the far side of a load strapped
//!   square over two edges, which is `μ` = [`OVER_EDGE`].
//! - **It is a spring** of a few percent: a load that settles by a centimetre lets go most of the pull a ratchet can give, which is why a driver
//!   stops after the first kilometres to pull again.
//! - **An edge cuts it.** One that is sharper than the web is thick is a blade to it (EN 1492-1's own bound for a sharp edge): what the web rubs there as it slips saws it through.
//!
//! The runs between an anchor and the load's edge are rows of the world, springs that only pull; those that lie on the load only pull it together.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_units::{Joules, Meters, Newtons, Seconds};

use crate::gear::web_sunned;

/// Polyester web over an edge: `e^(−μ π)` = 0.5, the far side's share EN 12195-1:2003 counts on.
pub const OVER_EDGE: f64 = 0.22;
/// How often a step passes the slip over the edges.
const PASSES: usize = 4;
/// The pulls a ratchet takes to tighten the whole strap over its edges.
const STROKES: usize = 40;

/// What a strap is made of.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Web {
    /// Its pull for its whole length again of stretch.
    pub stiffness: Newtons,
    /// The pull that breaks it.
    pub breaks: Newtons,
    /// How thick it is.
    pub thick: Meters,
    /// The work that saws it through over a sharp edge.
    pub saws: Joules,
}

impl Web {
    /// A polyester strap of lashing capacity `capacity`: 5 % longer at it (EN 12195-2 allows 7), twice as strong, 3 mm thick. Sawn
    /// through by 150 J on a cut plate's edge (an estimate).
    #[must_use]
    pub fn polyester(capacity: Newtons) -> Self {
        Self { stiffness: capacity * 20.0, breaks: capacity * 2.0, thick: Meters::new(3e-3), saws: Joules::new(150.0) }
    }
}

/// An edge of the load that the strap goes over.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Edge {
    /// Where it is in the load's axes, m.
    pub at: DVec3,
    /// How round it is; a corner protector's is a few centimetres.
    pub radius: Meters,
}

/// A strap over a load.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lashing {
    /// The deck and the load.
    pub bodies: [BodyId; 2],
    /// Its ends on the deck, in the deck's axes, m: the ratchet's first.
    pub anchors: [DVec3; 2],
    /// The strap.
    pub web: Web,
    /// How long it has lain in full sun, which takes a third of it in its first year ([`crate::gear::web_sunned`]).
    pub sunned: Seconds,
    edges: Vec<Edge>,
    /// Each run's length without a pull, m, from the ratchet's; one more than its edges.
    slack: Vec<f64>,
    /// Each run's pull as it stood at the last step, N.
    pulls: Vec<f64>,
    rows: [Option<ExternalRowId>; 2],
    /// How far it is sawn through, 0 to 1.
    cut: f64,
    parted: bool,
}

impl Lashing {
    /// A strap over `edges` between `anchors`, just taut as the two bodies stand. None if a body is not in the world or it goes over no edge.
    #[must_use]
    pub fn new(world: &World, bodies: [BodyId; 2], anchors: [DVec3; 2], edges: Vec<Edge>, web: Web) -> Option<Self> {
        let n = edges.len() + 1;
        let mut strap = Self {
            bodies,
            anchors,
            web,
            sunned: Seconds::new(0.0),
            edges,
            slack: Vec::new(),
            pulls: vec![0.0; n],
            rows: [None; 2],
            cut: 0.0,
            parted: false,
        };
        strap.slack = lengths(&strap.points(world)?);
        (n > 1).then_some(strap)
    }

    /// The pull in each run, from the ratchet's.
    pub fn pulls(&self) -> impl Iterator<Item = Newtons> + '_ {
        self.pulls.iter().map(|&t| Newtons::new(t))
    }

    /// Where it runs in the world, from the ratchet's anchor over the edges to the other.
    #[must_use]
    pub fn points(&self, world: &World) -> Option<Vec<DVec3>> {
        let [deck, load] = [world.pose(self.bodies[0])?, world.pose(self.bodies[1])?];
        let [first, last] = self.anchors.map(|a| deck.transform_point(a));
        let over = self.edges.iter().map(|e| load.transform_point(e.at));
        Some(core::iter::once(first).chain(over).chain(core::iter::once(last)).collect())
    }

    /// How far it is sawn through, 0 to 1, and whether it has parted.
    #[must_use]
    pub const fn worn(&self) -> (f64, bool) {
        (self.cut, self.parted)
    }

    /// Draws it with the ratchet until its first run holds `pull` over edges it has slipped round, as strokes of the handle do.
    pub fn ratchet(&mut self, world: &World, pull: Newtons) {
        let Some(points) = self.points(world) else { return };
        let runs = lengths(&points);
        for _ in 0..STROKES {
            if let (Some(own), Some(run)) = (self.slack.first_mut(), runs.first()) {
                *own = own.min(run / (1.0 + pull.value() / self.web.stiffness.value()));
            }
            self.slip(&points, &runs);
        }
        self.pulls = self.stretch(&runs);
    }

    /// Lets it slip over its edges, saws it where one is sharp, parts it if it must and pulls the two bodies together. Call it before each step.
    ///
    /// # Errors
    ///
    /// The world refused its rows (both bodies fixed, say).
    pub fn step(&mut self, world: &mut World) -> Result<(), JointError> {
        let Some(points) = self.points(world).filter(|_| !self.parted) else { return Ok(()) };
        let runs = lengths(&points);
        self.slip(&points, &runs);
        self.pulls = self.stretch(&runs);
        let most = self.pulls.iter().copied().fold(0.0, f64::max);
        if most > self.web.breaks.value() * (1.0 - self.cut) * web_sunned(self.sunned) {
            self.part(world);
            return Ok(());
        }
        let ends = [points.first().zip(points.get(1)), points.last().zip(points.iter().rev().nth(1))];
        let own = [(self.slack.first(), runs.first()), (self.slack.last(), runs.last())];
        for ((end, own), row) in ends.into_iter().zip(own).zip(&mut self.rows) {
            let (Some((&anchor, &edge)), (Some(own), Some(run))) = (end, own) else { continue };
            let along = (edge - anchor) / run.max(1e-9);
            let side = |body, force, point| RowSide::Body { body, force, point, moment: DVec3::ZERO };
            let sides = [side(self.bodies[0], along, anchor), side(self.bodies[1], -along, edge)];
            // The row's position grows as the ends near each other: it pulls while that is under nothing.
            let kind = ExternalKind::Compliant {
                stiffness: self.web.stiffness.value() / own,
                damping: 0.0,
                position: own - run,
                least: 0.0,
                most: self.web.breaks.value(),
            };
            match *row {
                Some(row) => {
                    world.set_external_row_sides(row, &sides);
                    world.set_external_row(row, kind);
                }
                None => *row = Some(world.add_external_row(&sides, kind)?),
            }
        }
        Ok(())
    }

    fn part(&mut self, world: &mut World) {
        for row in self.rows.iter_mut().filter_map(Option::take) {
            world.remove_external_row(row);
        }
        self.pulls.fill(0.0);
        self.parted = true;
    }

    /// Each run's pull at these lengths, N.
    fn stretch(&self, runs: &[f64]) -> Vec<f64> {
        let k = self.web.stiffness.value();
        runs.iter().zip(&self.slack).map(|(l, own)| k * (l / own - 1.0).max(0.0)).collect()
    }

    /// Moves web over each edge that one side pulls harder than its friction holds, until it does.
    fn slip(&mut self, points: &[DVec3], runs: &[f64]) {
        let k = self.web.stiffness.value();
        for _ in 0..PASSES {
            for ((edge, at), i) in self.edges.iter().zip(points.windows(3)).zip(0_usize..) {
                let ([a, b, c], Some([la, lb])) = (at, runs.get(i..i + 2)) else { continue };
                let Some([own_a, own_b]) = self.slack.get_mut(i..i + 2) else { continue };
                let (before, after) = (*b - *a, *c - *b);
                let turn = det::atan2(before.cross(after).length(), before.dot(after));
                let holds = det::exp(OVER_EDGE * turn);
                let [ta, tb] = [la / *own_a, lb / *own_b].map(|x| k * (x - 1.0).max(0.0));
                let both = *own_a + *own_b;
                let was = *own_a;
                if ta > holds * tb {
                    *own_a = shared(*la, *lb, both, holds);
                } else if tb > holds * ta {
                    *own_a = both - shared(*lb, *la, both, holds);
                } else {
                    continue;
                }
                *own_b = both - *own_a;
                if edge.radius.value() < self.web.thick.value() {
                    // The friction it slips against there, over how far it went.
                    self.cut = (self.cut + (ta - tb).abs() * (*own_a - was).abs() / self.web.saws.value()).min(1.0);
                }
            }
        }
    }
}

/// The unstretched length of the run `la` long that pulls `ratio` times as hard as its neighbour of `lb`, of the two's `both`: `la / a − 1 = ratio
/// (lb / (both − a) − 1)`, a quadratic in `a`.
fn shared(la: f64, lb: f64, both: f64, ratio: f64) -> f64 {
    let (q, c) = (1.0 - ratio, la * both);
    let b = q * both + la + ratio * lb;
    let own = 2.0 * c / (b + det::sqrt((b * b - 4.0 * q * c).max(0.0)));
    // Slack on both sides: nothing pulls, and it lies as it did, taut.
    if own.is_finite() && own > 0.0 { own.min(both) } else { la }
}

fn lengths(points: &[DVec3]) -> Vec<f64> {
    points.iter().zip(points.iter().skip(1)).map(|(a, b)| (*b - *a).length().max(1e-6)).collect()
}

#[cfg(test)]
mod tests;
