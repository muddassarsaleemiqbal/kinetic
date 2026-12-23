//! C2's dozer, small: set down before T3's heap, it settles onto its tracks, its stations sunk into the loam, and
//! drives into its push. The heap within the blade's reach (two mouldboard heights, `kn_couple_terrain::Blade`) is
//! about 30 t of loose soil, whose Coulomb push, `m g tan φ` at the soil's repose, is near what the tracks' grousers
//! can shear: by hand, `H = A c + W tan φ` over both tracks' ground (Bekker, *Introduction to Terrain-Vehicle Systems*,
//! 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 2), 2 × 3.22 m × 0.6 m × 5 kPa + 392 kN × tan 28° = 228
//! kN on the loam. So its operator takes a slice off the heap's side, within `H`, and goes on to the lane's end with it. Every tick of soil stays accounted for, and the site hashes alike on one thread and on many (the whole
//! cycle is the bench's, `examples/c2.rs`).

use kn_math::DVec3;
use kn_terrain_soil::SoilKind;

use super::measure::determinism;
use super::route::{Route, Seen};
use super::{Hands, Scene};
use crate::terrain::benches::{Bench, Cabs, Hold, Wetness};

/// The most the grousers can shear, N.
fn shear() -> f64 {
    let loam = SoilKind::Loam.params();
    let weight = 40_000.0 * 9.81;
    2.0 * 3.22 * 0.6 * loam.cohesion.value() + weight * libm::tan(loam.friction.value())
}

#[test]
fn c2_dozer_takes_a_slice_of_its_heap_within_its_grousers_shear() {
    let Some(mut scene) = Scene::new(1) else { panic!("the dozer was not built") };
    let mass = scene.site.world.bodies().filter_map(|b| scene.site.world.mass(b)).map(|m| m.mass.value()).sum::<f64>();
    assert!((mass - 40e3).abs() < 0.01 * 40e3, "{mass} kg");
    let (mut held, mut sunk) = (0.0_f64, 0.0_f64);
    for _ in 0..600 {
        let _ = scene.frame();
        let r = scene.readings()[0];
        assert!(r.leg == 0, "{r:?}");
        (held, sunk) = (held.max(r.push), sunk.max(r.sinkage));
    }
    let r = scene.readings()[0];
    assert!(scene.site.balanced());
    let shear = shear();
    assert!(held > 0.35 * shear && held < shear, "pushed {held} N against the grousers' {shear} N");
    assert!(r.at.x > 9.0 && r.at.y > 1.0 && r.at.y < 1.9, "{r:?}");
    // Its inner track goes over the loose toe of the heap beside its slice and presses that down by up to 0.6 m; its outer one runs
    // on loam, 0.1 m deep. Under a strip as narrow as a shoe the load goes deeper than the 2:1 spread had it (`docs/decisions.md` §944), and packs the
    // toe a tenth further.
    assert!(sunk > 1e-2 && sunk < 0.36, "{sunk} m");
    let (wide, one) = determinism(1, 8);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}

/// The same dozer on its own engine, hydrostatic drive and lift rams: it works its blade by its oil and pushes into the heap
/// within the same shear, its engine lugging and never stalling; and saved in its push it goes on bit for bit, its engine and
/// its oil too, read back into one never stepped.
#[test]
fn c2_a_dozer_works_on_its_own_engine() {
    let mut scene = Scene::powered(1).unwrap();
    let (mut held, mut slowest) = (0.0_f64, f64::INFINITY);
    for _ in 0..420 {
        let _ = scene.frame();
        let r = scene.readings()[0];
        let p = r.power.unwrap();
        held = held.max(r.push);
        slowest = slowest.min(p.engine.0);
        assert!(p.unsolved == 0, "{r:?}");
    }
    let r = scene.readings()[0];
    assert!(held > 0.35 * shear() && held < shear(), "pushed {held} N");
    assert!(r.at.x > 4.0, "{r:?}");
    assert!(slowest > 0.7 * crate::machines::hydrostat::RATED, "lugged to {slowest} rad/s");
    let site = || Scene::powered(1).unwrap().site;
    let r = crate::save::go_on(site(), site(), 10, 10).unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}

/// An operator whose tracks spin at the heap, his machine standing, backs off within two seconds, and comes back for half of
/// the slice he took: 0.6 m of it, on a line 0.6 m further out.
#[test]
fn a_dozer_that_stalls_comes_back_for_half_the_slice() {
    let mut route = Route::new(0.0);
    let (first, slice) = (route.aside, route.slice);
    let seen = |x: f64| Seen { position: DVec3::new(x, 1.6, first), belts: 1.2, ..Seen::default() };
    let steps = (0..480).take_while(|_| {
        let _ = route.ask(&seen(5.0), 1.0 / 240.0);
        route.leg == 0
    });
    assert!(steps.count() < 479);
    assert!(
        (route.slice - 0.5 * slice).abs() < 1e-12 && (route.aside - first - route.slice).abs() < 1e-12,
        "{route:?}"
    );
}

/// The terrain lab's dozer in a person's hands: it stands while they rest, lifts its blade, backs off at up to T3's 2 m/s and turns left on
/// its tracks as they ask, and its operator, given his levers back, drives on to his heap.
#[test]
fn a_person_drives_it_and_its_operator_takes_over_again() {
    let (mut site, cabs) = Bench::Blades.open(Wetness::Moist);
    let Some(Hold::Cabs(Cabs::Dozers(cabs))) = cabs else { panic!("no dozer") };
    let hull = cabs.hulls()[0];
    let mut held = |hands: Option<Hands>, seconds: u32| {
        cabs.take(0, hands);
        for _ in 0..60 * seconds {
            let _ = site.frame();
        }
        let pose = site.world.pose(hull).unwrap();
        let ahead = pose.rotation * DVec3::X;
        (cabs.readings()[0], libm::atan2(-ahead.z, ahead.x))
    };
    let rest = Hands::default();
    let (stood, _) = held(Some(rest), 2);
    assert!(stood.at.x.abs() < 0.05 && stood.leg == 0, "{stood:?}");
    let (lifted, _) = held(Some(Hands { blade: 1.0, ..rest }), 2);
    assert!((0.4..0.8).contains(&(lifted.blade - stood.blade)), "{} to {}", stood.blade, lifted.blade);
    let (back, straight) = held(Some(Hands { drive: -1.0, ..rest }), 4);
    // Slewing at 1 m/s² he covers 6 m in the 4 s, less what the drive lags and the tracks slip.
    println!("{:.2} m back, heading {straight:.3}", back.at.x);
    assert!((-6.0..-4.0).contains(&back.at.x) && straight.abs() < 0.05, "{back:?} {straight}");
    let (_, turned) = held(Some(Hands { turn: 1.0, ..rest }), 4);
    println!("turned {turned:.2} rad");
    assert!((0.6..1.7).contains(&turned), "{turned}");
    let (on, _) = held(None, 12);
    println!("his operator at {:.2} m, leg {}", on.at.x, on.leg);
    assert!(on.at.x > back.at.x + 1.0 && !cabs.taken(0), "{on:?}");
}
