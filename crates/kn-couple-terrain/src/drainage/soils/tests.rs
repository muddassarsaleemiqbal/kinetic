use kn_terrain::{Commit, Edit, Weather};
use kn_terrain_world::{MacroMap, Strata};
use kn_units::Seconds;

use super::*;

/// By WEPP's consolidated values worked by hand: Portneuf silt loam (67.4 % silt, 21.5 % sand, holding 0.33) `0.00035 − 0.000462 +
/// 0.000458` = 0.000346 s/m of its loose 0.0106, 0.033, held to 0.05; and 8.37 − 3.894 − 1.054 = 3.42 Pa over 3.1. Williams loam (32.4, 41.7
/// and 0.207) 0.000281 over 0.0045 = 0.062, and 3.88 over 3.4.
#[test]
fn settled_soil_stands_by_wepps_consolidated_values() {
    for (kind, silt, sand) in [
        (SoilKind::Sand, 0.055, 0.912),
        (SoilKind::Loam, 0.324, 0.417),
        (SoilKind::Clay, 0.383, 0.086),
        (SoilKind::Silt, 0.674, 0.215),
    ] {
        let (loose, holds) = (erodible(kind), SoilWater::of(kind).unwrap().field);
        let rill = (0.000_35 - 0.0014 * holds + 0.000_68 * silt).clamp(1e-5, 4e-3) / loose.rill;
        let critical = (8.37 - 11.8 * holds - 4.9 * sand).clamp(0.3, 7.0) / loose.critical;
        let [a, b] = settled(kind);
        println!("{kind:?}: {rill:.4} {critical:.3}");
        assert!((a - rill.clamp(0.05, 1.0)).abs() < 5e-3, "{kind:?} {rill}");
        assert!((b - critical.clamp(1.0, 4.0)).abs() < 0.05, "{kind:?} {critical}");
    }
}

/// Loose silt on a silt bank gives way as its kind's plots did, the bank beside it a twentieth as fast. Full ground pulls at 1 kPa and
/// drained at 33 (`θ_fc` by definition).
#[test]
fn a_bank_washes_a_twentieth_as_fast_as_what_lies_loose() {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Silt, 100_000)])));
    let (heap, bank) = (CellPos::new(4, 4), CellPos::new(20, 20));
    let laid = Edit::Deposit { cell: heap, kind: SoilKind::Silt, ticks: 200_000 };
    let _ = terrain.step(vec![Commit { body: 0, sub: 0, edit: laid }], &Weather::default(), Seconds::new(1.0 / 240.0));
    assert_eq!(stands(&terrain, heap, SoilKind::Silt).map(f64::to_bits), [1.0_f64; 2].map(f64::to_bits));
    let [rill, critical] = stands(&terrain, bank, SoilKind::Silt);
    assert!((rill - 0.05).abs() < 1e-12 && (critical - 1.10).abs() < 1e-12, "{rill} {critical}");
    let silt = SoilWater::of(SoilKind::Silt).unwrap();
    assert!((pull(silt, 1.0) - 1.0).abs() < 1e-12);
    assert!((pull(silt, silt.field / silt.porosity) - 33.0).abs() < 0.01);
}
