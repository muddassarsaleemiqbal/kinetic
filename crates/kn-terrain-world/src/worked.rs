//! What has been worked out of the ground and on to it, and what is left to work to a design (`terrain.md` §4.4): bank cut, loose moved and fill laid by volume, and what it weighs, so that
//! soil's swelling as it is dug and its shrinking as it is packed show as they are.
//!
//! These read the true ground: a person's view of the site and a contractor's measured quantities. No machine's own computer may ask them (decision §27).

use kn_units::{CubicMeters, Kilograms, Meters};

use crate::{CELL, CellPos, PATCH_CELLS, PatchKey, UNIT, World};

/// The soil worked so far on the ground that is made.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Worked {
    /// Native ground cut or caved, by the room it took there.
    pub bank: CubicMeters,
    /// Loose soil that lies on it now.
    pub loose: CubicMeters,
    /// Fill laid and packed.
    pub fill: CubicMeters,
    /// What the ground has lost weighs so much, wherever it is now.
    pub mass: Kilograms,
}

/// The cells of a made patch.
pub(crate) fn cells(key: PatchKey) -> impl Iterator<Item = CellPos> {
    let (px, pz) = key.coords();
    let (x0, z0) = (px * PATCH_CELLS, pz * PATCH_CELLS);
    (0..PATCH_CELLS).flat_map(move |z| (0..PATCH_CELLS).map(move |x| CellPos::new(x0 + x, z0 + z)))
}

/// Whole 40 µm units over one cell as a volume, m³.
fn volume(units: i64) -> f64 {
    i32::try_from(units).map_or(0.0, f64::from) * UNIT.value() * CELL.value() * CELL.value()
}

impl World {
    /// The soil worked so far. It looks at every made cell: for a person's view, now and then, and not for every step.
    #[must_use]
    pub fn worked(&self) -> Worked {
        let [mut bank, mut loose, mut fill] = [0.0; 3];
        for cell in self.patch_keys().into_iter().flat_map(cells) {
            bank += volume(self.dug_units(cell).max(0));
            loose += self.loose_deep(cell).value() * CELL.value() * CELL.value();
            fill += volume(self.fill_units(cell));
        }
        let [bank, loose, fill] = [bank, loose, fill].map(CubicMeters::new);
        Worked { bank, loose, fill, mass: self.dug().map_or(Kilograms::ZERO, |l| l.mass()) }
    }
}

/// The shape a site is to be worked to: heights on a level grid, a plane on each half of its squares. It pushes on nothing.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Design {
    /// Its north-west corner, east and south.
    corner: [Meters; 2],
    /// Its squares' sides, east and south.
    step: [Meters; 2],
    /// How many corners a row has, and the heights row by row, from the north.
    row: usize,
    heights: Vec<Meters>,
}

impl Design {
    /// Heights at the corners of a grid of `step` from `corner`, `row` to a row eastward, row by row southward. `None` for fewer than two by two, a row cut short, or a grid with no size.
    #[must_use]
    pub fn new(corner: [Meters; 2], step: [Meters; 2], row: usize, heights: Vec<Meters>) -> Option<Self> {
        let whole = row >= 2 && heights.len() >= 2 * row && heights.len().is_multiple_of(row);
        let sized = step.iter().all(|s| s.value() > 0.0 && s.is_finite());
        (whole && sized && heights.iter().all(|h| h.is_finite())).then_some(Self { corner, step, row, heights })
    }

    /// Its height at (`x`, `z`); none off its edges.
    #[must_use]
    pub fn level(&self, x: Meters, z: Meters) -> Option<Meters> {
        let rows = self.heights.len() / self.row;
        let along = |at: Meters, n: usize, corners: usize| {
            let from = (at - *self.corner.get(n)?).value() / self.step.get(n)?.value();
            let last = u32::try_from(corners - 1).ok()?;
            if !(0.0..=f64::from(last)).contains(&from) {
                return None;
            }
            let square = (0..last).rev().find(|&k| f64::from(k) <= from).unwrap_or(0);
            Some((usize::try_from(square).ok()?, from - f64::from(square)))
        };
        let ((i, u), (j, v)) = (along(x, 0, self.row)?, along(z, 1, rows)?);
        let at = |i: usize, j: usize| self.heights.get(j * self.row + i).map(|h| h.value());
        let [nw, ne, sw, se] = [at(i, j)?, at(i + 1, j)?, at(i, j + 1)?, at(i + 1, j + 1)?];
        // Split from its north-east corner to its south-west one.
        let high = if u + v <= 1.0 {
            nw + (ne - nw) * u + (sw - nw) * v
        } else {
            se + (sw - se) * (1.0 - u) + (ne - se) * (1.0 - v)
        };
        Some(Meters::new(high))
    }

    /// How far `ground` at `cell` is under it, positive to be filled and negative to be cut; none off its edges.
    #[must_use]
    pub fn cut_fill(&self, ground: &World, cell: CellPos) -> Option<Meters> {
        let [x, z] = middle(cell);
        Some(self.level(x, z)? - Meters::new(ground.surface(cell)))
    }

    /// What is left to cut and to fill on `ground` over all of it.
    #[must_use]
    pub fn left(&self, ground: &World) -> [CubicMeters; 2] {
        let rows = self.heights.len() / self.row;
        let over = |n: usize| f64::from(u32::try_from(n.saturating_sub(1)).unwrap_or(0));
        let far = [self.corner[0] + self.step[0] * over(self.row), self.corner[1] + self.step[1] * over(rows)];
        let [from, to] = [self.corner, far].map(|[x, z]| CellPos::under(x, z));
        let [mut cut, mut fill] = [0.0; 2];
        for cell in (from.z..=to.z).flat_map(|z| (from.x..=to.x).map(move |x| CellPos::new(x, z))) {
            let off = self.cut_fill(ground, cell).map_or(0.0, |m| m.value() * CELL.value() * CELL.value());
            (cut, fill) = (cut + (-off).max(0.0), fill + off.max(0.0));
        }
        [cut, fill].map(CubicMeters::new)
    }
}

/// The middle of `cell`, east and south.
fn middle(cell: CellPos) -> [Meters; 2] {
    [cell.x, cell.z].map(|c| CELL * (i32::try_from(c).map_or(0.0, f64::from) + 0.5))
}

#[cfg(test)]
mod tests {
    use kn_terrain_soil::SoilKind;

    use super::*;
    use crate::{MacroMap, Strata};

    /// 4 m³ of clay dug, 32 by 8 cells half a metre deep, and laid loose beside: by its densities it stands `ρ_b / ρ_l` times as big, and weighs what it did.
    #[test]
    fn dug_soil_swells_and_weighs_the_same() {
        let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])));
        let mut out = 0_u64;
        for cell in (0..8).flat_map(|z| (0..32).map(move |x| CellPos::new(x, z))) {
            w.make(PatchKey::of(cell));
            let (down, ticks) = w.cut_ticks(cell, 12_500).unwrap();
            w.set_bank(cell, i32::try_from(w.solid_units(cell) - down).unwrap());
            let n = u32::try_from(ticks[SoilKind::Clay.index()]).unwrap();
            assert!(w.deposit(CellPos::new(cell.x, cell.z + 16), SoilKind::Clay, n));
            out += u64::from(n);
        }
        let did = w.worked();
        let clay = SoilKind::Clay.params();
        let swells = clay.bank_density.value() / clay.loose_density.value();
        assert!((did.bank.value() - 2.0).abs() < 1e-9, "{did:?}");
        assert!((did.loose.value() / did.bank.value() / swells - 1.0).abs() < 1e-3, "{did:?} {swells}");
        assert!((did.mass.value() / (2.0 * clay.bank_density.value()) - 1.0).abs() < 1e-3 && out > 0);
        assert!(did.fill.value() == 0.0);
        // To a floor 0.5 m down, 0.2 m under and 0.3 m over what was dug: along 4 m by 1.
        let design = |high: f64| {
            let [corner, step] = [[0.0; 2], [4.0, 1.0]].map(|a| a.map(Meters::new));
            Design::new(corner, step, 2, vec![Meters::new(high); 4]).unwrap()
        };
        let left = |high: f64| design(high).left(&w).map(CubicMeters::value);
        assert!(left(-0.5).iter().all(|v| v.abs() < 1e-6));
        assert!((left(-0.7)[0] - 0.8).abs() < 1e-6 && (left(-0.2)[1] - 1.2).abs() < 1e-6);
    }

    /// A ramp and a crease: planes on each half of a square, and nothing off its edges.
    #[test]
    fn a_design_is_planes_between_its_corners() {
        let of = |heights: [f64; 6]| {
            Design::new([Meters::ZERO; 2], [Meters::new(2.0); 2], 3, heights.map(Meters::new).to_vec()).unwrap()
        };
        let at = |d: &Design, x: f64, z: f64| d.level(Meters::new(x), Meters::new(z)).map(Meters::value);
        let ramp = of([0.0, 1.0, 2.0, 0.5, 1.5, 2.5]);
        for (x, z) in [(0.0, 0.0), (0.7, 1.9), (3.1, 0.4), (4.0, 2.0)] {
            assert!((at(&ramp, x, z).unwrap() - (0.5 * x + 0.25 * z)).abs() < 1e-12);
        }
        assert!(at(&ramp, 4.1, 0.0).is_none() && at(&ramp, 1.0, -0.1).is_none());
        let crease = of([0.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        assert!(at(&crease, 1.0, 1.0).unwrap() == 0.0 && (at(&crease, 1.5, 1.5).unwrap() - 0.5).abs() < 1e-12);
        assert!(Design::new([Meters::ZERO; 2], [Meters::new(1.0); 2], 2, vec![Meters::ZERO; 3]).is_none());
    }
}
