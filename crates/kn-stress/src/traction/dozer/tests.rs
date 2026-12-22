//! C2's dozer, small: set down before T3's heap, it settles onto its tracks, its stations sunk into the loam, and
//! drives into its push. The heap within the blade's reach (two mouldboard heights, `kn_couple_terrain::Blade`) is
//! about 30 t of loose soil, whose Coulomb push, `m g tan φ` at the soil's repose, is near what the tracks' grousers
//! can shear: by hand, `H = A c + W tan φ` over both tracks' ground (Bekker, *Introduction to Terrain-Vehicle Systems*,
//! 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 2), 2 × 3.22 m × 0.6 m × 5 kPa + 392 kN × tan 28° = 228
//! kN on the loam. So the push stalls, within its first 3 s, at a load no less than most of `H`, and the operator
//! backs off. Every tick of soil stays accounted for, and the site hashes alike on one thread and on many (the whole
//! cycle is the bench's, `examples/c2.rs`).

use kn_terrain_soil::SoilKind;

use super::Scene;
use super::measure::determinism;

#[test]
fn c2_dozer_settles_and_stalls_its_push_at_the_grousers_shear() {
    let Some(mut scene) = Scene::new(1) else { panic!("the dozer was not built") };
    let loam = SoilKind::Loam.params();
    let area = 2.0 * 3.22 * 0.6;
    let weight = 40_000.0 * 9.81;
    let shear = area * loam.cohesion.value() + weight * libm::tan(loam.friction.value());
    let mut held = 0.0_f64;
    let mut stalled = None;
    for _ in 0..180 {
        let _ = scene.frame();
        let r = scene.readings()[0];
        if r.leg == 0 {
            held = held.max(r.push);
        } else {
            stalled = Some(r);
            break;
        }
    }
    assert!(scene.site.balanced());
    let Some(r) = stalled else { panic!("the push never stalled: held {held} N") };
    assert!(r.at.x.abs() < 0.1, "{r:?}");
    assert!(r.sinkage > 1e-3 && r.sinkage < 0.2, "{r:?}");
    assert!(held > 0.8 * shear, "stalled at {held} N against the grousers' {shear} N");
    let (wide, one) = determinism(1, 8);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}

/// The same dozer on its own engine and hydrostatic drive: its push stalls at the same shear, its engine lugging and never
/// stalling, and it backs off; and saved on the way back it goes on bit for bit, its engine and its oil too, read back
/// into one never stepped.
#[test]
fn c2_a_dozer_works_on_its_own_engine() {
    let mut scene = Scene::powered(1).unwrap();
    let (mut held, mut slowest) = (0.0_f64, f64::INFINITY);
    for _ in 0..300 {
        let _ = scene.frame();
        let r = scene.readings()[0];
        let p = r.power.unwrap();
        held = held.max(r.push);
        slowest = slowest.min(p.engine.0);
        assert!(p.unsolved == 0, "{r:?}");
    }
    let r = scene.readings()[0];
    assert!(held > 180e3, "pushed {held} N");
    assert!(r.leg >= 1 && r.at.x < -2.0, "{r:?}");
    assert!(slowest > 0.8 * crate::machines::hydrostat::RATED, "lugged to {slowest} rad/s");
    let site = || Scene::powered(1).unwrap().site;
    let r = crate::save::go_on(site(), site(), 10, 10).unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}
