//! Square cells on the ground plane, their members kept sorted by cell and then by slot.

use kn_math::DVec3;

/// A grid of square cells over the ground plane: each member's `(cell x, cell z, slot)`, sorted, so the members of a
/// cell are a contiguous run in ascending slot order and a query visits them in an order fixed by the data alone.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grid {
    size: f64,
    entries: Vec<(i64, i64, usize)>,
}

/// The floor of `v` as a whole number, bounded to ±2⁴⁰ (far past any world at any cell size), by its bits.
fn floor_whole(v: f64) -> i64 {
    let f = v.clamp(-1_099_511_627_776.0, 1_099_511_627_776.0).floor();
    let mut left = f.abs();
    let mut out = 0_i64;
    for bit in (0..41).rev() {
        let w = libm_ldexp(bit);
        if left >= w {
            left -= w;
            out |= 1_i64 << bit;
        }
    }
    if f < 0.0 { -out } else { out }
}

/// `2^bit` for `bit` in 0..64.
fn libm_ldexp(bit: u32) -> f64 {
    f64::from(1_u32 << (bit % 32)) * if bit >= 32 { 4_294_967_296.0 } else { 1.0 }
}

impl Grid {
    /// An empty grid of `size` m cells.
    #[must_use]
    pub fn new(size: f64) -> Self {
        Self { size: size.max(1e-3), entries: Vec::new() }
    }

    /// The cell holding `p`.
    fn cell(&self, p: DVec3) -> (i64, i64) {
        (floor_whole(p.x / self.size), floor_whole(p.z / self.size))
    }

    /// Fills the grid with `points`, each with its slot, reusing the grid's storage.
    pub fn rebuild(&mut self, points: impl Iterator<Item = (usize, DVec3)>) {
        self.entries.clear();
        for (slot, p) in points {
            let (x, z) = self.cell(p);
            self.entries.push((x, z, slot));
        }
        self.entries.sort_unstable();
    }

    /// Calls `visit` with the slot of every member in the 3 × 3 cells about `p`, cell by cell in ascending order and
    /// ascending slots within a cell.
    pub fn near(&self, p: DVec3, mut visit: impl FnMut(usize)) {
        let (cx, cz) = self.cell(p);
        for x in cx - 1..=cx + 1 {
            for z in cz - 1..=cz + 1 {
                let start = self.entries.partition_point(|e| (e.0, e.1) < (x, z));
                for e in self.entries.iter().skip(start).take_while(|e| e.0 == x && e.1 == z) {
                    visit(e.2);
                }
            }
        }
    }

    /// How many members the grid holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the grid is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}
