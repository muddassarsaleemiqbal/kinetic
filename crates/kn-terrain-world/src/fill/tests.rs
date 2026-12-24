//! Soil tilled onto a cell stands as ground of its own kind, to the tick, until a wheel squeezes it or a tool cuts it.

use kn_terrain_soil::{Proctor, SoilKind, compacted};
use kn_units::{Meters, Pascals, Seconds};

use crate::{CellPos, MacroMap, RegionKey, Strata, UNIT, World};

/// Loam's and clay's loose and bank densities, kg/m³, as `kn-terrain-soil` cites them.
fn densities(kind: SoilKind) -> (u32, u32) {
    let whole = |rho: f64| (0..4_000).find(|&n| f64::from(n) >= rho).unwrap();
    (whole(kind.params().loose_density.value()), whole(kind.params().bank_density.value()))
}

/// A contact's breadth.
const BREADTH: Meters = Meters::new(0.25);

/// Moist loam's moisture, 0.35 of its pores: near Proctor's optimum.
const MOIST: u8 = 89;

/// Half a metre of moist loam over clay, 0.1 m (2,500 units) of the loam dug from `cell` and laid back loose on it.
fn ploughed(cell: CellPos) -> World {
    let mut w = World::new(
        MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 12_500), (SoilKind::Clay, 50_000)])).with_moisture(MOIST),
    );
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
/// remembers its load. Squeezed back to where the ground was before the plough, its bank density, it pushes nothing out;
/// pressed deeper than the load can pack it, it gives the soil above the floor.
#[test]
fn tilled_soil_stands_at_its_loose_density_and_a_wheel_squeezes_it_as_far_as_its_load_packs_it() {
    let cell = CellPos::new(3, 4);
    let mut w = ploughed(cell);
    let (loose, bank) = densities(SoilKind::Loam);
    let _ = w.press(cell, 100_000, (Pascals::new(200e3), BREADTH));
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
            w.press(cell, floor, (Pascals::new(400e3), BREADTH)).iter().sum::<u64>(),
            u64::from(dug % loose) * u64::from(floor > 0)
        );
        assert_eq!(w.solid_units(cell), floor);
        assert_eq!(w.total().total() + u64::from(dug % loose), w.dug().unwrap().total());
    }
    // 2 cm deeper than the ground stood: denser than its bank, no denser than the load packs loam at its surface, and
    // the rest of the soil in the berms.
    let load = (Pascals::new(400e3), BREADTH);
    let out = w.press(cell, -500, load)[SoilKind::Loam.index()];
    let kept = w.fill(cell)[0];
    let most = compacted(SoilKind::Loam, f64::from(MOIST) / 255.0, load.0).value();
    let density = kept.density().value();
    assert!(density > 1.05 * f64::from(bank) && density < most, "packed to {density} of {most}");
    assert_eq!(kept.units, 2_000);
    assert!(out > 0);
    assert_eq!(u64::from(kept.ticks) + out, u64::from(units * loose));
}

/// Moist loam laid `lift` metres thick on clay and rolled in `passes` of a pneumatic roller's tyre 0.6 m broad at 650 kPa,
/// 0.15 s each: the densities of the lift after each pass, and the world.
fn rolled(lift: f64, moisture: u8, passes: usize) -> (Vec<f64>, World) {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])).with_moisture(moisture));
    let cell = CellPos::new(2, 2);
    let units = (0..100_000u32).find(|&n| f64::from(n) >= lift / UNIT.value()).unwrap();
    w.deposit_wide(cell, SoilKind::Loam, u64::from(units * densities(SoilKind::Loam).0));
    w.tread_in(cell, Meters::new(0.6));
    let all = w.total();
    let mut after = Vec::new();
    for _ in 0..passes {
        for _ in 0..36 {
            w.knead(cell, (Pascals::new(650e3), [Meters::new(0.6); 2]), Seconds::new(1.0 / 240.0));
        }
        after.push(w.fill(cell)[0].density().value());
    }
    assert_eq!(w.total(), all);
    assert_eq!(w.solid_units(cell), w.fill_units(cell));
    (after, w)
}

/// A lift of moist loam 0.2 m thick packs denser with every pass, most of it in the first four and little after eight, to
/// over its bank's density and 95 % of Proctor's greatest, the usual specification. A lift 1.5 m thick stays short of that,
/// loose underneath; a dry lift
/// packs less; and one too wet pumps: the roller packs it no further than its water lets it.
#[test]
fn a_roller_packs_thin_moist_lifts_and_not_deep_dry_or_wet_ones() {
    let greatest = Proctor::of(SoilKind::Loam).unwrap().greatest().value();
    let (thin, _) = rolled(0.2, MOIST, 12);
    assert!(thin.windows(2).all(|p| p[1] >= p[0]), "{thin:?}");
    let gained = |k: usize| (thin[k - 1] - 1_400.0) / (thin[11] - 1_400.0);
    assert!(gained(1) > 0.2 && gained(4) > 0.7 && gained(8) > 0.93, "{thin:?}");
    assert!(thin[11] > 0.95 * greatest && thin[11] < greatest, "{thin:?} of {greatest}");
    let (deep, _) = rolled(1.5, MOIST, 12);
    let (dry, _) = rolled(0.2, 0, 12);
    let (wet, w) = rolled(0.2, 230, 12);
    eprintln!("after twelve passes: {} thin, {} deep, {} dry, {} wet kg/m³", thin[11], deep[11], dry[11], wet[11]);
    assert!(deep[11] < 0.93 * greatest, "{deep:?}");
    assert!(dry[11] < 0.8 * greatest, "{dry:?}");
    assert_eq!(wet[11], 1_400.0);
    // And a rut pressed into the wet lift goes to the berms, all but none of it packed.
    let mut w = w;
    let cell = CellPos::new(2, 2);
    let floor = w.solid_units(cell) - 1_000;
    let out = w.press(cell, floor, (Pascals::new(300e3), Meters::new(0.6)));
    assert_eq!(out[SoilKind::Loam.index()], 1_000 * 1_400);
}

/// Lifts of one soil rolled one on the other become one layer, so a road is built of as many as it takes; a thin spill
/// on it stays loose and leaves the road its memory of its loads, and a new lift has none.
#[test]
fn a_road_is_built_in_lifts() {
    let (_, mut w) = rolled(0.2, MOIST, 8);
    let cell = CellPos::new(2, 2);
    w.remember(cell, Pascals::new(300e3));
    let carried = w.preconsolidation(cell);
    w.deposit_wide(cell, SoilKind::Loam, 500 * 1_400);
    w.tread_in(cell, Meters::new(0.6));
    assert_eq!((w.preconsolidation(cell), w.fill(cell).len()), (carried, 1));
    assert_eq!(w.loose_ticks(cell)[SoilKind::Loam.index()], 500 * 1_400);
    for lift in 0..12 {
        w.deposit_wide(cell, SoilKind::Loam, 5_000 * 1_400);
        w.tread_in(cell, Meters::new(0.6));
        assert_eq!(w.loose_ticks(cell), [0; 8], "lift {lift} lies loose");
        assert_eq!(w.preconsolidation(cell).value(), 0.0);
        for _ in 0..300 {
            w.knead(cell, (Pascals::new(650e3), [Meters::new(0.6); 2]), Seconds::new(1.0 / 240.0));
        }
        assert_eq!(w.fill(cell).len(), 1);
    }
    assert!(w.solid_units(cell) > 12 * 3_500);
}

/// A rut in native ground filled to its brim by its own banks sliding back stays a rut: the next wheel presses that
/// soil out and finds the packed floor under it, not new ground. Only soil heaped over the brim, thick enough to carry
/// the wheel, is ground.
#[test]
fn soil_slid_back_into_a_rut_is_no_new_ground() {
    let cell = CellPos::new(2, 2);
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Snow, 3_750), (SoilKind::Loam, 50_000)])));
    let wheel = Meters::new(0.25);
    let _ = w.press(cell, -3_800, (Pascals::new(200e3), wheel));
    let packed = w.preconsolidation(cell);
    // Its loose density in kg/m³ is its ticks in a unit: 0.2 mm over the brim.
    let ticks = u32::try_from(u64::from(densities(SoilKind::Snow).0) * 3_805).unwrap();
    assert!(w.deposit(cell, SoilKind::Snow, ticks));
    w.tread_in(cell, wheel);
    assert!(w.fill(cell).is_empty() && w.preconsolidation(cell) == packed, "{:?}", w.fill(cell));
    // Another 8 cm over the brim carries it.
    assert!(w.deposit(cell, SoilKind::Snow, u32::try_from(u64::from(densities(SoilKind::Snow).0) * 2_000).unwrap()));
    w.tread_in(cell, wheel);
    assert_eq!(w.fill(cell).len(), 1);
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

/// By hand: 0.1 m of loam dug and laid back stands 0.125 m thick at 1,400 kg/m³ over ground of 1,750, so over 0.25 m it weighs 1,575 and holds together as the bank does, with 5 kPa.
/// Rolled to `ρ` it is `t = (ρ − 1,750) / 309.2` of the way to Proctor's greatest, 2,059.2, where it has 65 kPa and 32°: a tool in it alone meets `5 + 60 t` kPa.
#[test]
fn fill_is_as_strong_to_dig_as_it_has_been_rolled() {
    let cell = CellPos::new(3, 4);
    let mut w = ploughed(cell);
    w.till(cell);
    let laid = w.packed(cell, SoilKind::Loam, Meters::new(0.25)).unwrap();
    assert!((laid.density.value() - 1_575.0).abs() < 0.1, "{laid:?}");
    assert!((laid.cohesion.value() - 5_000.0).abs() < 1e-6, "{laid:?}");
    for _ in 0..12 {
        w.knead(cell, (Pascals::new(650e3), [BREADTH, BREADTH]), Seconds::new(0.4));
    }
    let rolled = w.fill(cell)[0].density().value();
    let t = (rolled - 1_750.0) / 309.2;
    assert!(t > 0.5, "rolled to {rolled} kg/m³");
    let hard = w.packed(cell, SoilKind::Loam, Meters::new(0.05)).unwrap();
    assert!((hard.cohesion.value() - (5_000.0 + 60_000.0 * t)).abs() < 1.0, "{hard:?}");
    assert!((hard.friction.value().to_degrees() - (28.0 + 4.0 * t)).abs() < 1e-3, "{hard:?}");
    assert_eq!(w.packed(cell, SoilKind::Sand, Meters::new(0.05)), None);
}
