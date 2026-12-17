//! Cells and their neighbours.

use kn_units::Meters;

/// The side of one cell: 0.125 m, exact in binary (`terrain.md` §2.4).
pub const CELL: Meters = Meters::new(0.125);

/// One height unit: 40 µm. A cell's 15,625 mm² times 40 µm is 625 mm³, so one unit of soil at a whole density `ρ`
/// kg/m³ weighs exactly `ρ` ticks of 625 µg (`terrain.md` §2.4, note 4).
pub const UNIT: Meters = Meters::new(40e-6);

/// Height units in one cell's side: 0.125 m / 40 µm.
pub const UNITS_PER_CELL: i64 = 3125;

/// Cells along a loose block's side: 2 m.
pub const BLOCK_CELLS: i64 = 16;

/// Cells along a fine patch's side: 4 m.
pub const PATCH_CELLS: i64 = 32;

/// A cell, by its whole-cell coordinates east (`x`) and south (`z`) of the world's origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct CellPos {
    /// Cells east.
    pub x: i64,
    /// Cells south.
    pub z: i64,
}

impl CellPos {
    /// The cell at `x`, `z`.
    #[must_use]
    pub const fn new(x: i64, z: i64) -> Self {
        Self { x, z }
    }

    /// The cell under the point `x` east, `z` south; past ±2⁶³ cells, which do not exist, the edge.
    #[must_use]
    pub fn under(x: Meters, z: Meters) -> Self {
        let c = |m: f64| {
            let f = libm::floor(m / CELL.value());
            if f >= 0.0 {
                crate::relax::floor_u64(f).and_then(|n| i64::try_from(n).ok()).unwrap_or(i64::MAX)
            } else {
                crate::relax::floor_u64(-f).and_then(|n| i64::try_from(n).ok()).map_or(i64::MIN, |n| -n)
            }
        };
        Self::new(c(x.value()), c(z.value()))
    }

    /// The cell one step in `dir`.
    #[must_use]
    pub const fn step(self, dir: Dir) -> Self {
        Self { x: self.x + dir.dx, z: self.z + dir.dz }
    }

    /// Its place inside its loose block, `0..256`, row by row.
    #[must_use]
    pub fn in_block(self) -> usize {
        local(self.x, self.z, BLOCK_CELLS)
    }

    /// Its place inside its fine patch, `0..1024`, row by row.
    #[must_use]
    pub fn in_patch(self) -> usize {
        local(self.x, self.z, PATCH_CELLS)
    }
}

/// A row-by-row index inside a square of `side` cells (a power of two).
fn local(x: i64, z: i64, side: i64) -> usize {
    let i = z.rem_euclid(side) * side + x.rem_euclid(side);
    usize::try_from(i).unwrap_or(0)
}

/// A step to one of the eight neighbours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dir {
    /// Cells east.
    pub dx: i64,
    /// Cells south.
    pub dz: i64,
    /// Whether it is a diagonal step, whose run is √2 cells.
    pub diagonal: bool,
}

/// The eight neighbours in their fixed order: the row above, the two sides, the row below.
pub const DIRS: [Dir; 8] = [
    Dir { dx: -1, dz: -1, diagonal: true },
    Dir { dx: 0, dz: -1, diagonal: false },
    Dir { dx: 1, dz: -1, diagonal: true },
    Dir { dx: -1, dz: 0, diagonal: false },
    Dir { dx: 1, dz: 0, diagonal: false },
    Dir { dx: -1, dz: 1, diagonal: true },
    Dir { dx: 0, dz: 1, diagonal: false },
    Dir { dx: 1, dz: 1, diagonal: true },
];
