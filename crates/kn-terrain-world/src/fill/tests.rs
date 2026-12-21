//! Soil tilled onto a cell stands as ground of its own kind, to the tick, until a wheel squeezes it or a tool cuts it.

use kn_terrain_soil::SoilKind;
use kn_units::Pascals;

use crate::{CellPos, MacroMap, RegionKey, Strata, World};

/// Loam's and clay's loose and bank densities, kg/m³, as `kn-terrain-soil` cites them.
fn densities(kind: SoilKind) -> (u32, u32) {
    let whole = |rho: f64| (0..4_000).find(|&n| f64::from(n) >= rho).unwrap();
    (whole(kind.params().loose_density.value()), whole(kind.params().bank_density.value()))
}

/// Half a metre of loam over clay, 0.1 m (2,500 units) of the loam dug from `cell` and laid back loose on it.
fn ploughed(cell: CellPos) -> World {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 12_500), (SoilKind::Clay, 50_000)])));
    let (lower, ticks) = w.cut_ticks(cell, 2_500).unwrap();
    assert_eq!(lower, 2_500);
    w.set_bank(cell, -2_500);
    for (kind, n) in SoilKind::ALL.into_iter().zip(ticks) {
        w.deposit_wide(cell, kind, n);
    }
    w
}

/// The soil dug, `2500 ρ_b` ticks, tilled, stands `2500 ρ_b / ρ_l` units thick on the cut, swelled over the ground it
/// came from by the ratio of its densities; the leftover of less than a unit stays loose, and the ground no longer
/// remembers its load. Squeezed deeper than it can give, it comes to its bank density, the ground where it was before
/// the plough within a unit, and pushes nothing out; pressed deeper still, it gives the soil above the floor.
#[test]
fn tilled_soil_stands_at_its_loose_density_and_a_wheel_squeezes_it_back_to_its_bank_density() {
    let cell = CellPos::new(3, 4);
    let mut w = ploughed(cell);
    let (loose, bank) = densities(SoilKind::Loam);
    let _ = w.press(cell, 100_000, Pascals::new(200e3));
    w.till(cell);
    let dug = 2_500 * bank;
    let units = dug / loose;
    assert_eq!(w.solid_units(cell), i64::from(units) - 2_500);
    assert_eq!(w.loose_ticks(cell)[SoilKind::Loam.index()], dug % loose);
    assert_eq!(w.preconsolidation(cell).value(), 0.0);
    assert_eq!(w.total(), w.dug().unwrap());
    // A wheel 1 cm down, then to where the ground stood: every tick stays in the cell.
    for floor in [i64::from(units) - 2_750, 0] {
        assert_eq!(
            w.press(cell, floor, Pascals::new(50e3)).iter().sum::<u64>(),
            u64::from(dug % loose) * u64::from(floor > 0)
        );
        assert_eq!(w.solid_units(cell), floor);
        assert_eq!(w.total().total() + u64::from(dug % loose), w.dug().unwrap().total());
    }
    // 1 cm deeper than the ground stood: 250 units of loam at its bank density go to the berms.
    let out = w.press(cell, -250, Pascals::new(80e3));
    let share = i64::from(250 * bank) - i64::try_from(out[SoilKind::Loam.index()]).unwrap();
    assert!((0..=i64::from(loose)).contains(&share), "gave {out:?}");
}

/// Clay tilled over loam reads as clay down to its foot and as the native loam under it; a cut through both takes the
/// clay's ticks and then the loam's at its bank density, and the soil dug and the soil moved agree to the tick once it
/// lies on a neighbour. Saved and read back, the ground is the same.
#[test]
fn fill_keeps_its_kind_over_the_native_ground_and_comes_back_from_a_save() {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 12_500)])));
    let cell = CellPos::new(-3, 40);
    let (loose, _) = densities(SoilKind::Clay);
    assert!(w.deposit(cell, SoilKind::Clay, 1_000 * loose));
    w.till(cell);
    assert_eq!((w.solid_units(cell), w.fill_units(cell)), (1_000, 1_000));
    assert_eq!(w.kind_at(cell, 1_000), Some(SoilKind::Clay));
    assert_eq!(w.kind_at(cell, 1), Some(SoilKind::Clay));
    assert_eq!(w.kind_at(cell, 0), Some(SoilKind::Loam));
    assert_eq!(w.kind_at(cell, -12_500), None);
    let bytes = w.save().unwrap();
    assert_eq!(World::restore(w.ground().clone(), &bytes).unwrap(), w);
    let before = w.total().total();
    let (lower, ticks) = w.cut_ticks(cell, 1_500).unwrap();
    assert_eq!(lower, 1_500);
    assert_eq!(ticks[SoilKind::Clay.index()], u64::from(1_000 * loose));
    assert_eq!(ticks[SoilKind::Loam.index()], u64::from(500 * densities(SoilKind::Loam).1));
    w.set_bank(cell, -500);
    assert!(w.fill(cell).is_empty());
    for (kind, n) in SoilKind::ALL.into_iter().zip(ticks) {
        w.deposit_wide(CellPos::new(5, 40), kind, n);
    }
    assert_eq!(w.total().total(), before + w.dug().unwrap().total());
    // Put away and brought back, the soil is all there.
    w.till(CellPos::new(5, 40));
    let (sum, kept) = (w.total(), w.clone());
    for _ in 0..8 {
        let _ = crate::cave_pass(&mut w);
        let _ = crate::relax_pass(&mut w);
    }
    let region = RegionKey { x: 0, z: 0 };
    assert!(w.stow(region, 0).unwrap(), "not quiet");
    assert_eq!(w.total(), sum);
    assert!(w.unstow(region).unwrap().is_some());
    assert_eq!(w.fill(CellPos::new(5, 40)), kept.fill(CellPos::new(5, 40)));
}
