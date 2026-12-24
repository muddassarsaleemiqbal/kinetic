//! Shallow ruts the weather smooths out (`terrain.md` §10.2 Q5, the owner's decision): rain beating on bare soil knocks
//! it down from what stands proud into what lies low, so a wheel's rut and its berms fade over weeks of rain and thaw,
//! while anything deeper than [`DEEPEST`] stays until it is graded.
//!
//! **How fast.** The Water Erosion Prediction Project's law for ground a machine has left uneven: its height falls as
//! `exp(−(R / b)^0.6)` in the rain `R` since, `b = 63 + 62.7 ln(50 m) + 1570 c − 2500 c²` millimetres for a soil of clay
//! fraction `c` and organic fraction `m` (E. E. Alberts et al., "Soil component", WEPP hillslope profile model
//! documentation, NSERL report 10, 1995, eqs 7.5.2, 7.5.4 and 7.6.1). The ground keeps no account of how old each rut is,
//! so its fall is taken as `exp(−R / b)`: the same at `R = b`, slower in the first rain and faster in the last. Stones
//! do not wash, so gravel and crushed rock keep their ruts, and frozen ground keeps its own till it thaws. A thaw slumps them
//! too, by its own law (`crate::weather`'s `heave`).
//!
//! **Where to.** A cell's soil goes to its four neighbours by how much more it stands out of the ground round it than
//! they do, which is how splash moves it. Its standing out is reckoned from the eight cells half a metre round it, so a
//! hillside does not creep and no edge is worn where the healing stops. The share that goes makes a tyre's rut, two cells
//! wide, fall at that rate as it starts; it slows as the ground beside it comes down with it. Soil only moves from cell to
//! cell, so not a tick is lost.

use kn_terrain_soil::{SoilKind, ticks_in};
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PatchKey};
use kn_units::{Kilograms, KilogramsPerSquareMeter};

use super::run::Terrain;

/// The deepest rut the weather heals, m.
pub const DEEPEST: f64 = 0.05;
/// The least difference it still levels, m: a fifth of a millimetre.
const LEVEL: f64 = 2e-4;
/// How far round a cell the ground it stands out of is read, cells: half a metre.
const ROUND: i64 = 4;
/// The most of the law's exponent taken in one pass over the cells, and the most passes at once.
const PASS: f64 = 0.1;
const PASSES: u32 = 40;
/// The cells a window holds beyond its patch: a ring's, and the ring round those.
const RIM: i64 = 2 * ROUND;
/// A window's cells along a side: the patch, one more on its far sides, and its rims.
const SIDE: i64 = PATCH_CELLS + 1 + 2 * RIM;
/// The pairs of cells across the ring: one of each, the other opposite.
const ACROSS: [(i64, i64); 4] = [(ROUND, 0), (0, ROUND), (ROUND, ROUND), (ROUND, -ROUND)];

/// The rain that takes a soil's ruts to `1/e`, mm, or none for ground that does not wash: WEPP's `b`, with each kind's clay
/// and organic fractions at the middle of its texture class (sand 5 % clay and 1 % organic, sandy loam 12 % and 2 %, clay
/// 50 % and 2 %, silt 15 % and 2 %) and peat as half organic, past the law's own soils.
fn washes(kind: SoilKind) -> Option<f64> {
    let (clay, organic) = match kind {
        SoilKind::Sand => (0.05, 0.01),
        SoilKind::Loam => (0.12, 0.02),
        SoilKind::Clay => (0.50, 0.02),
        SoilKind::Silt => (0.15, 0.02),
        SoilKind::Peat => (0.0, 0.5),
        SoilKind::Gravel | SoilKind::Snow | SoilKind::CrushedRock => return None,
    };
    Some(63.0 + 62.7 * kn_math::det::ln(50.0 * organic) + 1570.0 * clay - 2500.0 * clay * clay)
}

/// What smooths the ground, and how much of it in one pass.
#[derive(Clone, Copy)]
enum Wear {
    /// Rain, mm.
    Rain(f64),
    /// A thaw, the same exponent for whatever soil it moves (`crate::weather`'s `heave`).
    Thaw(f64),
}

impl Wear {
    /// The exponent a rut in `kind` falls by: none for ground this leaves alone.
    fn exponent(self, kind: SoilKind) -> Option<f64> {
        let washed = washes(kind)?;
        Some(match self {
            Self::Rain(mm) => mm / washed,
            Self::Thaw(by) => by,
        })
    }
}

/// A patch's surface and the ring round it, m.
struct Window {
    origin: CellPos,
    heights: Vec<f64>,
}

impl Window {
    fn at(&self, dx: i64, dz: i64) -> f64 {
        let index = (dz + RIM) * SIDE + dx + RIM;
        usize::try_from(index).ok().and_then(|i| self.heights.get(i)).copied().unwrap_or(0.0)
    }

    /// How far the cell stands out of the ground round it, or none where it lies in or over more than the weather heals.
    fn stands(&self, dx: i64, dz: i64) -> Option<f64> {
        let round = ACROSS.into_iter().any(|(x, z)| self.deep(dx + x, dz + z) || self.deep(dx - x, dz - z));
        (!round && !self.deep(dx, dz)).then(|| 0.25 * self.over(dx, dz).into_iter().sum::<f64>())
    }

    /// How far the cell stands over the middle of each pair across its ring.
    fn over(&self, dx: i64, dz: i64) -> [f64; 4] {
        ACROSS.map(|(x, z)| self.at(dx, dz) - 0.5 * (self.at(dx + x, dz + z) + self.at(dx - x, dz - z)))
    }

    /// Whether the cell lies in or stands over more than the weather heals.
    fn deep(&self, dx: i64, dz: i64) -> bool {
        self.over(dx, dz).into_iter().any(|over| over.abs() > DEEPEST)
    }
}

/// One move: from a cell to its neighbour, a height of soil, m.
struct Move {
    from: CellPos,
    to: CellPos,
    height: f64,
}

impl Terrain {
    /// Smooths the ruts of patch `key` by `rain` on bare ground.
    pub fn heal(&mut self, key: PatchKey, rain: KilogramsPerSquareMeter) {
        self.reach(key);
        // The quickest soil's, so that no kind goes too far in a pass.
        let quickest = SoilKind::ALL.into_iter().filter_map(washes).fold(f64::MAX, f64::min);
        let mut left = rain.value().max(0.0);
        for _ in 0..PASSES {
            let now = left.min(PASS * quickest);
            if now <= 0.0 || !self.smooth(key, Wear::Rain(now)) {
                return;
            }
            left -= now;
        }
    }

    /// Smooths the ruts of the patches a thaw has slumped, each by its exponent.
    pub(super) fn slump(&mut self, slumped: &[(PatchKey, f64)]) {
        for &(key, by) in slumped {
            let _ = self.smooth(key, Wear::Thaw(by));
        }
    }

    /// The surface over patch `key`.
    fn window(&self, key: PatchKey) -> Window {
        let origin = key.origin();
        let cells = (-RIM..SIDE - RIM).flat_map(|dz| (-RIM..SIDE - RIM).map(move |dx| (dx, dz)));
        let heights = cells.map(|(dx, dz)| self.world.surface(CellPos::new(origin.x + dx, origin.z + dz))).collect();
        Window { origin, heights }
    }

    /// One pass of `wear` over patch `key`: whether anything moved.
    fn smooth(&mut self, key: PatchKey, wear: Wear) -> bool {
        let window = self.window(key);
        let mut moves = Vec::new();
        for dz in 0..PATCH_CELLS {
            for dx in 0..PATCH_CELLS {
                let Some(here) = window.stands(dx, dz) else { continue };
                for (x, z) in [(dx + 1, dz), (dx, dz + 1)] {
                    let Some(there) = window.stands(x, z) else { continue };
                    let cell = |x: i64, z: i64| CellPos::new(window.origin.x + x, window.origin.z + z);
                    let over = here - there;
                    let (from, to) = if over > 0.0 { (cell(dx, dz), cell(x, z)) } else { (cell(x, z), cell(dx, dz)) };
                    // Soil goes only onto ground already made.
                    let made = |c: CellPos| self.world.patch(PatchKey::of(c)).is_some();
                    if over.abs() > LEVEL && made(from) && made(to) {
                        moves.push(Move { from, to, height: over.abs() });
                    }
                }
            }
        }
        let mut moved = false;
        for Move { from, to, height } in moves {
            let Some((kind, most)) = self.washable(from) else { continue };
            let Some(by) = wear.exponent(kind) else { continue };
            // A rut two cells wide takes a share from one side, and of its eight cells round two lie in it: it stands out
            // by three quarters of its depth.
            let share = (1.0 - kn_math::det::exp(-by)) / 0.75;
            let volume = share * height * CELL.value() * CELL.value();
            let mass = Kilograms::new(volume * kind.params().loose_density.value());
            let Some((ticks, _)) = ticks_in(mass) else { continue };
            let taken = self.wash(from, kind, u32::try_from(ticks).unwrap_or(u32::MAX).min(most));
            self.settle(to, kind, taken);
            moved |= taken > 0;
        }
        moved
    }
}

#[cfg(test)]
mod tests;
