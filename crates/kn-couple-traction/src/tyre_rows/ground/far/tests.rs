//! A tyre read from afar against the same tyre near by, which TY-06 holds to Wong's modes (`super::super::tests`).

use kn_terrain::Terrain;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata};

use super::super::tests::drawn;

/// `kind`, `moisture` of 255 of its pores full, over a flat field.
fn field_of(kind: SoilKind, moisture: u8) -> Terrain {
    Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 125_000)])).with_moisture(moisture))
}

/// Rolling over dry and moist loam, sand and wet clay, at its placard pressure and aired down, it sinks as deep and pays as much
/// for its rut far away as near by, once its load has stood on it for some seconds.
#[test]
fn far_away_it_sinks_and_drags_as_it_does_near_by() {
    let cases = [
        (SoilKind::Loam, 0, 3.5),
        (SoilKind::Loam, 0, 0.8),
        (SoilKind::Sand, 26, 3.5),
        (SoilKind::Clay, 160, 3.5),
        (SoilKind::Clay, 230, 3.5),
    ];
    for (kind, moisture, bar) in cases {
        {
            let run = |far: bool| {
                let mut ground = field_of(kind, moisture);
                let (sunk, drag, tyre, ..) = drawn(bar, (1.0, None, far), 1_440, &mut ground);
                (sunk, drag, tyre.tyre().load().value())
            };
            let (near, far) = (run(false), run(true));
            println!("{kind:?} {moisture} at {bar} bar: near {near:.4?}, far {far:.4?}");
            assert!((far.0 / near.0 - 1.0).abs() < 0.08, "{kind:?} {moisture} at {bar}: sank {} for {}", far.0, near.0);
            assert!(
                (far.1 / near.1 - 1.0).abs() < 0.12,
                "{kind:?} {moisture} at {bar}: drags {} for {}",
                far.1,
                near.1
            );
        }
    }
}

/// Spun on the spot at 2 m/s of tread it digs itself in far away as it does near by, and pulls itself out of its own hole
/// once it rolls again.
#[test]
fn far_away_a_spinning_tyre_bogs_as_it_does_near_by() {
    let spun = |far: bool, steps: u32| {
        let mut loam = field_of(SoilKind::Loam, 0);
        drawn(3.5, (0.0, Some(5.0), far), steps, &mut loam).0
    };
    let (near, far) = (spun(false, 960), spun(true, 960));
    let stands = spun(true, 240);
    println!("dug {far:.4} m far away, {near:.4} near by, from {stands:.4}");
    assert!(far > 2.0 * stands && (far / near - 1.0).abs() < 0.12, "{far} for {near}");
    let mut loam = field_of(SoilKind::Loam, 0);
    let (rolls, ..) = drawn(3.5, (1.0, None, true), 720, &mut loam);
    let (pulls, ..) = drawn(3.5, (1.0, Some(3.1), true), 720, &mut loam);
    println!("rolls {rolls:.4} m deep, pulling {pulls:.4}");
    assert!(pulls >= rolls && pulls < 1.12 * rolls, "{pulls} for {rolls}");
}
