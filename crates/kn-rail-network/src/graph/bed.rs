//! What an edge's rails are fastened to, and how far each has been spread for good (`rail.md` §4.2).
//!
//! A fastening's set is kept at each sleeper, [`SLEEPERS`] apart, and read between them as the straight line a stiff
//! rail makes, so a wheel that spreads a rail between two sleepers moves both, by what puts the rail there out as far
//! as it was pushed and by no more than that asks (the least movement).

use kn_units::{Meters, Newtons, NewtonsPerMeter};
use serde::{Deserialize, Serialize};

use super::network::{EdgeId, Side};

/// The sleepers' spacing, m: 600 mm (EN 13230-1's main-line track).
pub(super) const SLEEPERS: f64 = 0.6;

/// An edge's fastenings: how stiffly each rail is held sideways under a wheel, and the load past which it gives.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Bed {
    /// The edge.
    pub(super) edge: EdgeId,
    /// One rail's sideways stiffness under a wheel.
    pub stiffness: NewtonsPerMeter,
    /// The sideways load one rail is held against: 150 to 250 kN on concrete sleepers, 55 to 85 kN on aged timber.
    pub yield_load: Newtons,
    /// Each sleeper's set outward, m: the inner rail's, then the outer's.
    sets: Vec<[f64; 2]>,
}

fn rail(side: Side) -> usize {
    match side {
        Side::Inner => 0,
        Side::Outer => 1,
    }
}

#[expect(clippy::as_conversions, clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a bounded count")]
fn index(sleepers: f64) -> usize {
    sleepers.clamp(0.0, 1e9) as usize
}

impl Bed {
    /// The fastenings of `edge`, `length` long, none of them spread.
    pub(super) fn new(edge: EdgeId, length: Meters, stiffness: NewtonsPerMeter, yield_load: Newtons) -> Self {
        let sleepers = index(libm::ceil(length.value() / SLEEPERS)) + 1;
        Self { edge, stiffness, yield_load, sets: vec![[0.0; 2]; sleepers] }
    }

    /// The sleeper behind `station` and its share of a load there, the next one's the rest.
    fn between(&self, station: Meters) -> (usize, f64) {
        let last = self.sets.len().saturating_sub(2);
        let at = station.value() / SLEEPERS;
        let behind = index(at).min(last);
        let past = at - libm::floor(at) + if index(at) > last { 1.0 } else { 0.0 };
        (behind, 1.0 - past.clamp(0.0, 1.0))
    }

    /// How far each rail is set outward at `station`: the inner's, then the outer's.
    #[must_use]
    pub fn set_at(&self, station: Meters) -> [Meters; 2] {
        let (i, w) = self.between(station);
        let a = self.sets.get(i).copied().unwrap_or_default();
        let b = self.sets.get(i + 1).copied().unwrap_or(a);
        let mix = |k: usize| {
            let at = |s: &[f64; 2]| s.get(k).copied().unwrap_or(0.0);
            Meters::new(w * at(&a) + (1.0 - w) * at(&b))
        };
        [mix(0), mix(1)]
    }

    /// Spreads the rail on `side` outward by `by` more at `station`.
    pub fn spread(&mut self, station: Meters, side: Side, by: Meters) {
        if !by.value().is_finite() {
            return;
        }
        let (i, w) = self.between(station);
        let square = w * w + (1.0 - w) * (1.0 - w);
        for (j, share) in [(i, w), (i + 1, 1.0 - w)] {
            if let Some(set) = self.sets.get_mut(j).and_then(|s| s.get_mut(rail(side))) {
                *set += by.value() * share / square;
            }
        }
    }
}
