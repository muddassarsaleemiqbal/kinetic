//! Shoring: sheet piles, a trench box's plates or a wall held against a face (`terrain.md` §4.3).
//!
//! A plate stops the caving behind it: over it a face has to hold only what stands above the plate's top, as if the
//! plate's top were its toe. It holds nothing where the ground in front is dug out more than [`UNDER`] below its foot,
//! since the soil then runs out under it (29 CFR 1926.652(e)(2)(i) lets a trench go two feet below its shield's bottom).

use kn_units::Meters;

use crate::coord::{CELL, CellPos, PatchKey, UNIT};
use crate::world::World;

/// How far below a plate's foot the ground in front may lie, m: two feet.
const UNDER: f64 = 0.61;

/// A plate standing in the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shore {
    /// Its two ends in plan: east and south.
    pub ends: [[Meters; 2]; 2],
    /// The height of its foot.
    pub foot: Meters,
    /// The height of its top.
    pub top: Meters,
}

/// A cell's middle, m.
fn middle(cell: CellPos) -> [f64; 2] {
    // Whole cells near the world's origin: exact far past any site.
    let at = |c: i64| (f64::from(i32::try_from(c).unwrap_or(i32::MAX)) + 0.5) * CELL.value();
    [at(cell.x), at(cell.z)]
}

/// Which side of the line from `a` to `b` the point `p` lies on, as twice a signed area.
fn side(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> f64 {
    let ([ax, az], [bx, bz], [px, pz]) = (a, b, p);
    (bx - ax) * (pz - az) - (bz - az) * (px - ax)
}

impl Shore {
    /// Whether the line between the middles of `from` and `to` crosses it.
    fn between(&self, from: CellPos, to: CellPos) -> bool {
        let [a, b] = self.ends.map(|e| e.map(Meters::value));
        let (p, q) = (middle(from), middle(to));
        (side(a, b, p) >= 0.0) != (side(a, b, q) >= 0.0) && (side(p, q, a) >= 0.0) != (side(p, q, b) >= 0.0)
    }

    /// Whether it comes within `reach` of the patch `key`.
    fn near(&self, key: PatchKey, reach: f64) -> bool {
        let o = middle(key.origin());
        let half = 0.5 * f64::from(32u8) * CELL.value();
        (0..2).all(|k| {
            let at = |e: usize| self.ends.get(e).and_then(|p| p.get(k)).map_or(0.0, |m| m.value());
            let c = o.get(k).copied().unwrap_or(0.0) + half;
            at(0).min(at(1)) <= c + half + reach && at(0).max(at(1)) >= c - half - reach
        })
    }
}

/// The toe's height that a crest at `crest` sees at `toe`, the ground there at `surface` units: raised to the top of any
/// plate of `shores` between them that holds.
pub(super) fn toe_height(shores: &[Shore], crest: CellPos, toe: CellPos, surface: f64) -> f64 {
    let holding = shores.iter().filter(|s| s.foot.value() - UNDER <= surface * UNIT.value() && s.between(crest, toe));
    holding.map(|s| s.top.value() / UNIT.value()).fold(surface, f64::max)
}

impl World {
    /// The plates standing in the ground.
    #[must_use]
    pub fn shores(&self) -> &[Shore] {
        &self.shores
    }

    /// Sets the plates standing in the ground from now on. The faces beside a plate that is gone or has moved are
    /// checked for caving on the next pass.
    pub fn set_shores(&mut self, shores: Vec<Shore>) {
        if shores == self.shores {
            return;
        }
        let gone: Vec<Shore> = self.shores.iter().filter(|s| !shores.contains(s)).copied().collect();
        for key in self.patch_keys() {
            if gone.iter().any(|s| s.near(key, 1.0)) {
                self.unsettle(key);
            }
        }
        self.shores = shores;
    }

    /// The plates that matter to the faces of patch `key`, looking `reach` metres out of it.
    pub(super) fn shores_near(&self, key: PatchKey, reach: f64) -> Vec<Shore> {
        self.shores.iter().filter(|s| s.near(key, reach)).copied().collect()
    }
}
