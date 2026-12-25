//! The baked layer.

use rayon::prelude::*;

use crate::coord::{CellPos, PatchKey};
use crate::directory::Directory;
use crate::spread::least;
use crate::world::World;

/// The mean change that bakes: 5 cm (`terrain.md` §2.5).
pub const BAKE_THRESHOLD_MM: i64 = 50;

/// Fine cells along a macro cell's side: 2 m of 0.125 m.
const SIDE: i64 = 16;

/// Mean ground changes by macro cell, in millimetres.
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct BakedLayer {
    /// Each macro cell's change, keyed by its node's Morton key.
    cells: Directory<u64, i32>,
}

impl BakedLayer {
    /// The baked change at macro cell `i`, `j` (2 m), in millimetres: zero where none baked.
    #[must_use]
    pub fn at(&self, i: i64, j: i64) -> i32 {
        self.cells.get(PatchKey::at(i, j).0).copied().unwrap_or(0)
    }

    /// The mean baked change over a coarser level's cell: `level` 1 is 8 m (4 × 4 macro cells), 2 is 32 m (16 × 16),
    /// and so on; level 0 is [`Self::at`].
    #[must_use]
    pub fn mean(&self, level: u32, i: i64, j: i64) -> i32 {
        let side = 1i64 << (2 * level.min(8));
        let (i0, j0) = (i * side, j * side);
        let mut sum = 0i64;
        for (key, &mm) in self.cells.iter() {
            let (x, z) = PatchKey(key).coords();
            if (i0..i0 + side).contains(&x) && (j0..j0 + side).contains(&z) {
                sum += i64::from(mm);
            }
        }
        // Rounded toward zero, as each macro cell's own mean is.
        i32::try_from(sum / (side * side)).unwrap_or(0)
    }

    /// How many macro cells carry a change.
    #[must_use]
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    /// Whether none does.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }
}

impl World {
    /// Bakes patch `key`'s four macro cells: each one's mean change of the surface (solid and loose) from the macro
    /// ground, kept where it is 5 cm or more, cleared where it is less.
    pub fn bake(&mut self, key: PatchKey) {
        self.lay_baked(self.baked_of(key));
    }

    /// [`Self::bake`] of each of the patches `keys`, what they come to found at once.
    pub fn bake_each(&mut self, keys: &[PatchKey]) {
        let each: Vec<[(u64, i32); 4]> =
            keys.par_iter().with_min_len(least(keys.len(), 15)).map(|&key| self.baked_of(key)).collect();
        each.into_iter().for_each(|cells| self.lay_baked(cells));
    }

    /// Keeps the changes of macro `cells`, by their keys, mm, that are 5 cm or more, and clears the others.
    fn lay_baked(&mut self, cells: [(u64, i32); 4]) {
        for (node, whole) in cells {
            if i64::from(whole).abs() < BAKE_THRESHOLD_MM {
                let _ = self.baked.cells.remove(node);
            } else if let Some(v) = self.baked.cells.get_or_insert_with(node, || whole) {
                *v = whole;
            }
        }
    }

    /// The mean change of the surface of patch `key`'s four macro cells from the macro ground, mm, each with its key.
    fn baked_of(&self, key: PatchKey) -> [(u64, i32); 4] {
        let o = key.origin();
        let mut walk = self.walk();
        [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(mx, mz)| {
            let (x0, z0) = (o.x + mx * SIDE, o.z + mz * SIDE);
            let mut sum = 0.0f64;
            let cells = (z0..z0 + SIDE).flat_map(|z| (x0..x0 + SIDE).map(move |x| CellPos::new(x, z)));
            for (c, (solid, loose)) in cells.zip(self.heights(CellPos::new(x0, z0), [SIDE; 2])) {
                let d = i32::try_from(solid - walk.spot(c).original_units()).map_or(0.0, f64::from);
                sum += d + loose;
            }
            // Units are 40 µm: a mean of `sum / 256` units is `sum / 256 / 25` mm, rounded toward zero.
            let mm = (sum / 6400.0).trunc();
            // A macro node's Morton key (the same interleaving as a patch's).
            let node = PatchKey::at(x0.div_euclid(SIDE), z0.div_euclid(SIDE)).0;
            (node, if mm.abs() < 2_147_483_647.0 { i32::try_from(mm_to_i64(mm)).unwrap_or(0) } else { 0 })
        })
    }

    /// The baked layer.
    #[must_use]
    pub const fn baked(&self) -> &BakedLayer {
        &self.baked
    }
}

/// A whole float as an `i64` (the caller keeps it in range).
fn mm_to_i64(x: f64) -> i64 {
    let n = crate::relax::floor_u64(x.abs()).and_then(|n| i64::try_from(n).ok()).unwrap_or(0);
    if x < 0.0 { -n } else { n }
}
