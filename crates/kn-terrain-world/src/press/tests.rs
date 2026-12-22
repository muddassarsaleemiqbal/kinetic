//! A pressed rut pushes out exactly the soil above its floor, loose first, and the ground remembers the pressure.

use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::{Meters, Pascals};

use crate::{CELL, CellPos, MacroMap, Strata, World};

/// A contact's breadth.
const BREADTH: Meters = Meters::new(0.25);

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
    let out = w.press(cell, -10_000, (Pascals::new(80e3), BREADTH));
    assert_eq!(w.solid_units(cell), -10_000);
    assert_eq!(out[SoilKind::Loam.index()], 10_000 * 1_750);
    assert_eq!(out.iter().sum::<u64>(), 10_000 * 1_750);
    // Past the loam into clay: 0.1 m more of loam (2,500 units) and 0.2 m of clay (5,000 units).
    let out = w.press(cell, -17_500, (Pascals::new(80e3), BREADTH));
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
    let out = w.press(cell, 250, (Pascals::new(30e3), BREADTH));
    assert_eq!(out[SoilKind::Loam.index()], 1_050_000);
    assert_eq!(w.loose_ticks(cell)[SoilKind::Loam.index()], 350_000);
    assert_eq!(w.solid_units(cell), 0);
    // A floor above the surface pushes nothing out.
    assert_eq!(w.press(cell, 400, (Pascals::new(30e3), BREADTH)), [0; 8]);
}

#[test]
fn the_ground_remembers_the_greatest_pressure_to_two_parts_in_ten_thousand_and_never_less() {
    let mut w = ground();
    let cell = CellPos::new(-5, 7);
    assert_eq!(w.preconsolidation(cell).value(), 0.0);
    for p in [12.0, 1.0e3, 47.3e3, 210e3, 3.3e6] {
        let _ = w.press(cell, 0, (Pascals::new(p), BREADTH));
        let got = w.preconsolidation(cell).value();
        assert!(got >= p * (1.0 - 1e-6) && got <= p * 1.000_22, "{p} remembered as {got}");
        // Pressed again at what it remembers, the memory stays as it is.
        for _ in 0..100 {
            let _ = w.press(cell, 0, (w.preconsolidation(cell), BREADTH));
        }
        assert_eq!(w.preconsolidation(cell).value(), got, "{p}: the memory crept");
    }
    let _ = w.press(cell, 0, (Pascals::new(1e3), BREADTH));
    assert!(w.preconsolidation(cell).value() >= 3.3e6, "a lighter load never lowers the memory");
}

#[test]
fn soil_pushed_out_heaps_at_its_angle_of_repose_in_the_step_that_pushed_it() {
    let mut w = ground();
    let edge = CellPos::new(10, 4);
    let mut lump = [0u64; 8];
    // A rut twenty cells wide, 5 cm of loose loam from each.
    lump[SoilKind::Loam.index()] = 1_250 * 1_400;
    for _ in 0..20 {
        w.heap(edge, [3, 1], lump);
    }
    let heap: Vec<f64> = (0..12).map(|n| w.surface(CellPos::new(10 + n, 4 + (n + 1) / 3))).collect();
    let repose = libm::tan(SoilKind::Loam.params().repose.value());
    for (&a, &b) in heap.iter().zip(heap.iter().skip(1)) {
        // A lump is 5 cm thick, and it lies where the side was below repose before it.
        assert!(a - b <= repose * CELL.value() * 2.0_f64.sqrt() + 0.05 + 1e-9, "{heap:?}");
        assert!(a >= b - 0.05, "it falls away from the rut: {heap:?}");
    }
    assert!(heap[0] < 0.45, "a heap, not a wall of 1 m: {heap:?}");
    assert_eq!(w.total().total(), 20 * 1_250 * 1_400);
}

#[test]
fn soil_with_no_way_out_and_soil_against_a_bank_stay_at_the_edge() {
    let mut w = ground();
    let edge = CellPos::new(0, 0);
    let mut lump = [0u64; 8];
    lump[SoilKind::Sand.index()] = 1_000_000;
    for _ in 0..5 {
        w.heap(edge, [0, 0], lump);
    }
    assert_eq!(w.loose_ticks(edge)[SoilKind::Sand.index()], 5_000_000);
    w.set_bank(CellPos::new(19, 0), 2_000);
    w.heap(CellPos::new(20, 0), [-1, 0], lump);
    assert_eq!(w.loose_ticks(CellPos::new(20, 0))[SoilKind::Sand.index()], 1_000_000);
    w.heap(edge, [1, 0], [0; 8]);
    assert_eq!(w.total().total(), 6_000_000);
}
