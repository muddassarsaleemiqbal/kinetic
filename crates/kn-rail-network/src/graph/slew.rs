//! Track that has been pushed off its line, both rails together, and rails that have broken (`rail.md` §4.3).

use kn_units::Meters;
use serde::{Deserialize, Serialize};

use super::bed::SLEEPERS;
use super::network::{Crossing, EdgeId, Network, Side};

/// How far each sleeper of an edge has gone towards the track's lateral, m.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(super) struct Slewed {
    pub(super) edge: EdgeId,
    asides: Vec<f64>,
}

#[expect(clippy::as_conversions, clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a bounded count")]
fn index(sleepers: f64) -> usize {
    sleepers.clamp(0.0, 1e9) as usize
}

impl Slewed {
    /// How far the track has gone at `station`: a cubic through the sleepers, that a rail bent round them makes with no corner.
    pub(super) fn aside(&self, station: Meters) -> Meters {
        let along = station.value() / SLEEPERS;
        let last = self.asides.len().saturating_sub(1);
        let i = index(along).min(last.saturating_sub(1));
        let t = (along - f64::from(u32::try_from(i).unwrap_or(u32::MAX))).clamp(0.0, 1.0);
        let lies = |k: usize| self.asides.get(k.min(last)).copied().unwrap_or(0.0);
        let (before, a, b, after) = (lies(i.saturating_sub(1)), lies(i), lies(i + 1), lies(i + 2));
        let (out, home) = (0.5 * (b - before), 0.5 * (after - a));
        let (t2, t3) = (t * t, t * t * t);
        let near = (2.0 * t3 - 3.0 * t2 + 1.0) * a + (t3 - 2.0 * t2 + t) * out;
        Meters::new(near + (3.0 * t2 - 2.0 * t3) * b + (t3 - t2) * home)
    }
}

impl Network {
    /// Edge `edge`'s track lies `asides` off its line at its sleepers from its start on, 600 mm apart, towards its lateral; in place of what it
    /// lay before. False where there is no such edge.
    pub fn slew(&mut self, edge: EdgeId, asides: impl Iterator<Item = Meters>) -> bool {
        if self.edge(edge).is_none() {
            return false;
        }
        let asides = asides.map(Meters::value);
        if let Some(slewed) = self.slewed.iter_mut().find(|s| s.edge == edge) {
            slewed.asides.clear();
            slewed.asides.extend(asides);
        } else {
            self.slewed.push(Slewed { edge, asides: asides.collect() });
        }
        true
    }

    /// How far edge `edge`'s track has been set off its line at `station` ([`Self::slew`]); `None` where it never was.
    #[must_use]
    pub fn slewed(&self, edge: EdgeId, station: Meters) -> Option<Meters> {
        self.slewed.iter().find(|s| s.edge == edge).map(|s| s.aside(station))
    }

    /// The rail on `side` of edge `edge` has broken at `station` and its ends stand `gap` apart, however far they did before. A wheel of `radius`
    /// sinks between them until it stands on both, `g² / 8 r`, and strikes the far one.
    pub fn part(&mut self, edge: EdgeId, (side, station): (Side, Meters), gap: Meters, radius: Meters) {
        let half = gap.max(Meters::ZERO) * 0.5;
        let dip = Meters::new(half.value() * half.value() / (2.0 * radius.value().max(0.1)));
        let broken = Crossing { edge, from: station - half, to: station + half, side, dip };
        let near = |c: &&mut Crossing| {
            c.edge == edge && c.side == side && (c.middle() - station).value().abs() < 0.5 * SLEEPERS
        };
        match self.crossings.iter_mut().find(near) {
            Some(crossing) => *crossing = broken,
            None => self.crossings.push(broken),
        }
    }
}
