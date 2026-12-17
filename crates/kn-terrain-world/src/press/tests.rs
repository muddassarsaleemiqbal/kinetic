//! A pressed rut pushes out exactly the soil above its floor, loose first, and the ground remembers the pressure.

use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::Pascals;

use crate::{CellPos, MacroMap, Strata, World};

fn ground() -> World {
    World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 12_500), (SoilKind::Clay, 50_000)])))
}

/// The loose soil and the bank lost so far, together, by kind.
fn held(w: &World) -> Ledger {
    let mut sum = w.total();
    let _ = sum.absorb(&mut w.dug().unwrap());
    sum
}

#[test]
fn a_rut_pushes_out_the_bank_above_its_floor_to_the_tick() {
    let mut w = ground();
    let cell = CellPos::new(3, 4);
    // 0.4 m down through 0.5 m of loam: 10,000 units at 1,750 ticks a unit.
    let out = w.press(cell, -10_000, Pascals::new(80e3));
    assert_eq!(w.solid_units(cell), -10_000);
    assert_eq!(out[SoilKind::Loam.index()], 10_000 * 1_750);
    assert_eq!(out.iter().sum::<u64>(), 10_000 * 1_750);
    // Past the loam into clay: 0.1 m more of loam (2,500 units) and 0.2 m of clay (5,000 units).
    let out = w.press(cell, -17_500, Pascals::new(80e3));
    assert_eq!(out[SoilKind::Loam.index()], 2_500 * 1_750);
    assert_eq!(
        out[SoilKind::Clay.index()],
        5_000 * Strata::new(&[(SoilKind::Clay, 1)]).ticks(0, 1).unwrap()[SoilKind::Clay.index()]
    );
    assert_eq!(held(&w).total(), w.dug().unwrap().total());
}

#[test]
fn a_rut_in_loose_soil_lifts_only_the_share_above_its_floor() {
    let mut w = ground();
    let cell = CellPos::new(0, 0);
    // 1,400,000 ticks of loose loam at 1,400 kg/m³: 1,000 units (4 cm) on the bank.
    assert!(w.deposit(cell, SoilKind::Loam, 1_400_000));
    let out = w.press(cell, 250, Pascals::new(30e3));
    assert_eq!(out[SoilKind::Loam.index()], 1_050_000);
    assert_eq!(w.loose_ticks(cell)[SoilKind::Loam.index()], 350_000);
    assert_eq!(w.solid_units(cell), 0);
    // A floor above the surface pushes nothing out.
    assert_eq!(w.press(cell, 400, Pascals::new(30e3)), [0; 8]);
}

#[test]
fn the_ground_remembers_the_greatest_pressure_to_two_parts_in_ten_thousand_and_never_less() {
    let mut w = ground();
    let cell = CellPos::new(-5, 7);
    assert_eq!(w.preconsolidation(cell).value(), 0.0);
    for p in [12.0, 1.0e3, 47.3e3, 210e3, 3.3e6] {
        let _ = w.press(cell, 0, Pascals::new(p));
        let got = w.preconsolidation(cell).value();
        assert!(got >= p * (1.0 - 1e-6) && got <= p * 1.000_22, "{p} remembered as {got}");
        // Pressed again at what it remembers, the memory stays as it is.
        for _ in 0..100 {
            let _ = w.press(cell, 0, w.preconsolidation(cell));
        }
        assert_eq!(w.preconsolidation(cell).value(), got, "{p}: the memory crept");
    }
    let _ = w.press(cell, 0, Pascals::new(1e3));
    assert!(w.preconsolidation(cell).value() >= 3.3e6, "a lighter load never lowers the memory");
}
