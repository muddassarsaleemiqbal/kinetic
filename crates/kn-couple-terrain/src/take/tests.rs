use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_tool::{CellIndex, Stroke};
use kn_terrain_world::{CellPos, MacroMap, Strata, World};
use kn_units::Meters;

use crate::take::take;

/// A unit of bank: one 0.125 m cell, 40 µm deep (`terrain.md` §2.4).
const UNIT_VOLUME: f64 = 0.125 * 0.125 * 40e-6;
const LOAM: i64 = 2_500;
const CLAY: i64 = 5_000;

fn rho(kind: SoilKind) -> f64 {
    kind.params().bank_density.value()
}

fn whole(kind: SoilKind) -> u64 {
    let r = rho(kind);
    assert_eq!(r, libm::floor(r), "{kind:?}'s bank density is a whole number");
    (0u64..).find(|&n| f64::from(u32::try_from(n).unwrap()) >= r).unwrap()
}

fn world() -> World {
    World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, LOAM), (SoilKind::Clay, CLAY)])))
}

/// Terrain test 16 (`terrain.md` §8): soil cut from the bank by a swept lip comes into the ledger at exactly the mass
/// the cells lost, `ρ V` by kind from the strata; tipped back out as loose soil, every tick of it is on the ground.
#[test]
fn a_cut_carries_the_banks_exact_mass_and_puts_it_all_back() {
    let mut w = world();
    let depth = 3_750; // 0.15 m: all the loam and 0.05 m of the clay under it.
    let m = Meters::new;
    let cut =
        Stroke::new(m(0.125))
            .sweep([[m(0.0), m(0.0)], [m(0.0), m(0.5)]], [[m(1.0), m(0.0)], [m(1.0), m(0.5)]], |_| depth);
    assert_eq!(cut.len(), 32, "a 1 m by 0.5 m sweep covers 8 by 4 cells");
    let taken = take(&mut w, &cut);
    assert_eq!(taken.cells.len(), 32);

    let per_cell = [(SoilKind::Loam, LOAM), (SoilKind::Clay, depth - LOAM)];
    let mut want = Ledger::new();
    let mut mass = 0.0;
    for (kind, units) in per_cell {
        let n = u64::try_from(units * 32).unwrap();
        assert!(want.add(kind, n * whole(kind)));
        mass += f64::from(u32::try_from(units * 32).unwrap()) * UNIT_VOLUME * rho(kind);
    }
    assert_eq!(taken.soil, want, "every tick of each kind");
    assert!(
        (taken.soil.mass().value() - mass).abs() < 1e-12 * mass,
        "{} kg vs ρV {mass} kg",
        taken.soil.mass().value()
    );
    for &(cell, units) in &taken.cells {
        assert_eq!(units, depth);
        assert_eq!(w.solid_units(cell), w.original_units(cell) - depth);
    }

    // Tipped out on one cell, it is all on the ground: nothing made, nothing lost.
    assert_eq!(w.total(), Ledger::new());
    let tip = CellPos::new(20, 0);
    for kind in SoilKind::ALL {
        w.deposit_wide(tip, kind, taken.soil.ticks(kind));
    }
    assert_eq!(w.total(), taken.soil);
}

/// A cut stops at bedrock: the cell gives up its whole soil and no more.
#[test]
fn a_cut_stops_at_bedrock() {
    let mut w = world();
    let cell = CellIndex { x: 3, z: -2 };
    let taken = take(&mut w, &[(cell, LOAM + CLAY + 1_000)]);
    assert_eq!(taken.cells, vec![(CellPos::new(3, -2), LOAM + CLAY)]);
    assert_eq!(taken.soil.ticks(SoilKind::Loam), u64::try_from(LOAM).unwrap() * whole(SoilKind::Loam));
    assert_eq!(taken.soil.ticks(SoilKind::Clay), u64::try_from(CLAY).unwrap() * whole(SoilKind::Clay));
    let again = take(&mut w, &[(cell, 1)]);
    assert!(again.cells.is_empty() && again.soil == Ledger::new(), "bedrock gives nothing");
}
