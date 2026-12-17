//! Morton keys: blocks and patches ordered along a Z-curve, so a sorted list of them is in one fixed order on every
//! machine and nearby ones sit near each other (`terrain.md` §6.5).

use crate::coord::{BLOCK_CELLS, CellPos, PATCH_CELLS};

/// A loose block (16 × 16 cells), by its Morton key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct BlockKey(pub u64);

/// A fine patch (32 × 32 cells), by its Morton key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct PatchKey(pub u64);

impl BlockKey {
    /// The block at block coordinates `bx`, `bz`.
    #[must_use]
    pub fn at(bx: i64, bz: i64) -> Self {
        Self(key(bx, bz))
    }

    /// The block holding `cell`.
    #[must_use]
    pub fn of(cell: CellPos) -> Self {
        Self(key(cell.x.div_euclid(BLOCK_CELLS), cell.z.div_euclid(BLOCK_CELLS)))
    }

    /// Its block coordinates.
    #[must_use]
    pub fn coords(self) -> (i64, i64) {
        unkey(self.0)
    }

    /// Its first (north-west) cell.
    #[must_use]
    pub fn origin(self) -> CellPos {
        let (bx, bz) = self.coords();
        CellPos::new(bx * BLOCK_CELLS, bz * BLOCK_CELLS)
    }

    /// The block `dx`, `dz` blocks away.
    #[must_use]
    pub fn offset(self, dx: i64, dz: i64) -> Self {
        let (bx, bz) = self.coords();
        Self(key(bx + dx, bz + dz))
    }
}

impl PatchKey {
    /// The patch at patch coordinates `px`, `pz`.
    #[must_use]
    pub fn at(px: i64, pz: i64) -> Self {
        Self(key(px, pz))
    }

    /// The patch holding `cell`.
    #[must_use]
    pub fn of(cell: CellPos) -> Self {
        Self(key(cell.x.div_euclid(PATCH_CELLS), cell.z.div_euclid(PATCH_CELLS)))
    }

    /// Its patch coordinates.
    #[must_use]
    pub fn coords(self) -> (i64, i64) {
        unkey(self.0)
    }

    /// Its first (north-west) cell.
    #[must_use]
    pub fn origin(self) -> CellPos {
        let (px, pz) = self.coords();
        CellPos::new(px * PATCH_CELLS, pz * PATCH_CELLS)
    }
}

/// A macro tile (128 × 128 macro cells of 2 m: 256 m), by its Morton key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct TileKey(pub u64);

impl TileKey {
    /// The tile at tile coordinates `tx`, `tz`.
    #[must_use]
    pub fn at(tx: i64, tz: i64) -> Self {
        Self(key(tx, tz))
    }

    /// Its tile coordinates.
    #[must_use]
    pub fn coords(self) -> (i64, i64) {
        unkey(self.0)
    }
}

/// The bias that maps a signed coordinate to an unsigned one: coordinates within ±2³¹ map one to one.
const BIAS: i64 = 1 << 31;

/// Interleaves two coordinates' bits, `x` in the even bits.
fn key(x: i64, z: i64) -> u64 {
    spread(biased(x)) | (spread(biased(z)) << 1)
}

/// The two coordinates of a key.
fn unkey(k: u64) -> (i64, i64) {
    (i64::from(squeeze(k)) - BIAS, i64::from(squeeze(k >> 1)) - BIAS)
}

/// A coordinate as an unsigned 32-bit number; a coordinate past ±2³¹ (beyond any world) clamps.
fn biased(c: i64) -> u32 {
    u32::try_from((c + BIAS).clamp(0, i64::from(u32::MAX))).unwrap_or(0)
}

/// Spreads 32 bits to the even bits of 64.
fn spread(v: u32) -> u64 {
    let mut x = u64::from(v);
    x = (x | (x << 16)) & 0x0000_FFFF_0000_FFFF;
    x = (x | (x << 8)) & 0x00FF_00FF_00FF_00FF;
    x = (x | (x << 4)) & 0x0F0F_0F0F_0F0F_0F0F;
    x = (x | (x << 2)) & 0x3333_3333_3333_3333;
    (x | (x << 1)) & 0x5555_5555_5555_5555
}

/// Gathers the even bits of 64 into 32.
fn squeeze(k: u64) -> u32 {
    let mut x = k & 0x5555_5555_5555_5555;
    x = (x | (x >> 1)) & 0x3333_3333_3333_3333;
    x = (x | (x >> 2)) & 0x0F0F_0F0F_0F0F_0F0F;
    x = (x | (x >> 4)) & 0x00FF_00FF_00FF_00FF;
    x = (x | (x >> 8)) & 0x0000_FFFF_0000_FFFF;
    x = (x | (x >> 16)) & 0x0000_0000_FFFF_FFFF;
    u32::try_from(x).unwrap_or(0)
}
