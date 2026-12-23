//! C2's dozer, small: set down before T3's heap, it settles onto its tracks, its stations sunk into the loam, and
//! drives into its push. The heap within the blade's reach (two mouldboard heights, `kn_couple_terrain::Blade`) is
//! about 30 t of loose soil, whose Coulomb push, `m g tan φ` at the soil's repose, is near what the tracks' grousers
//! can shear: by hand, `H = A c + W tan φ` over both tracks' ground (Bekker, *Introduction to Terrain-Vehicle Systems*,
//! 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 2), 2 × 3.22 m × 0.6 m × 5 kPa + 392 kN × tan 28° = 228
//! kN on the loam. So its operator takes a slice off the heap's side, within `H`, and goes on to the lane's end with it. Every tick of soil stays accounted for, and the site hashes alike on one thread and on many (the whole
//! cycle is the bench's, `examples/c2.rs`).

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, MacroTile, Strata};
use kn_units::Meters;

use super::measure::determinism;
use super::route::{Route, Seen};
use super::{Cabs, Hands, Scene};
use crate::terrain::Site;
use crate::terrain::benches::{self, Bench, Hold, Wetness};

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
    // toe a tenth further. How far it cuts in there hangs on the last bits of its shoes' forces: solved seven ways that agree to those, it sank 0.316 to
    // 0.332 m five times and 0.391 and 0.397 m twice (§974).
    assert!(sunk > 1e-2 && sunk < 0.45, "{sunk} m");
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
    let Some(Hold::Cabs(benches::Cabs::Dozers(cabs))) = cabs else { panic!("no dozer") };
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

/// Over humps of up to 8 cm on 4 to 10 m a dozer's hull pitches and heaves, and a blade that nobody lifted would go up and down with it by some centimetres; on its laser the blade keeps to one plane within one, and what
/// it leaves between the tracks is as level.
#[test]
fn a_laser_holds_its_blade_to_a_grade_that_its_hull_does_not() {
    let mut world = World::new(Settings::default());
    let map = humps();
    let (dozer, gauge, hull) = super::dozer(&mut world, &map, (1, true), 0.0).unwrap();
    let dozer = dozer.with_laser(&mut world, DVec3::new(12.0, 0.0, -14.0));
    let mut site = Site::new(world, Terrain::new(map), Weather::default(), vec![Box::new(dozer)]);
    let cabs = Cabs::of([(gauge, hull)]);
    let drive = |site: &mut Site, hands: Hands, frames: u32| {
        cabs.take(0, Some(hands));
        (0..frames).for_each(|_| {
            let _ = site.frame();
        });
        cabs.readings()[0]
    };
    // Its laser levels itself, its blade is let down to just over the ground, and as it sets off its lever takes the grade 5 cm lower.
    let mut r = drive(&mut site, Hands::default(), 360);
    while r.blade > 0.02 {
        r = drive(&mut site, Hands { blade: -0.5, ..Hands::default() }, 1);
    }
    cabs.guide(0);
    let on = Hands { drive: 0.5, ..Hands::default() };
    drive(&mut site, Hands { blade: -0.5, ..on }, 120);
    // The receiver's place on the hull now, and how high each second leaves it: on its mast, and had the blade stayed where it is on the hull.
    let mast = cabs.readings()[0].guide.unwrap().1[1].position;
    let place = |site: &Site| site.world.pose(hull).unwrap();
    let fixed = place(&site).inverse().transform_point(mast);
    let (mut lows, mut rides) = (Vec::new(), Vec::new());
    for _ in 0..12 {
        r = drive(&mut site, on, 60);
        lows.push(r.guide.and_then(|g| g.0.low).unwrap_or(9.0));
        rides.push(place(&site).transform_point(fixed).y);
    }
    // How far half of them are off their middle.
    let middle = |mut of: Vec<f64>| {
        of.sort_by(f64::total_cmp);
        of.get(of.len() / 2).copied().unwrap_or(9.0)
    };
    let off = |of: &[f64]| {
        let mean = middle(of.to_vec());
        middle(of.iter().map(|h| (h - mean).abs()).collect())
    };
    // Behind its blade. Clods that fell back lie on it here and there.
    let heights: Vec<f64> = (0..200)
        .map(|k| 5.0 + 0.25 * f64::from(k))
        .take_while(|x| *x < r.at.x - 1.0)
        .map(|x| site.terrain().world().surface(CellPos::under(Meters::new(x), Meters::new(r.at.z))))
        .collect();
    let (cut, held, rode) = (off(&heights), off(&lows), off(&rides));
    println!("at {:.1} m: cut {:.1} mm, blade {:.1} mm, hull {:.1} mm", r.at.x, 1e3 * cut, 1e3 * held, 1e3 * rode);
    println!("{lows:.3?}\n{rides:.3?}\n{heights:.3?}");
    assert!(r.at.x > 9.0 && site.balanced(), "{r:?}");
    assert!(held < 0.01 && rode > 2.0 * held && cut < 0.02 && lows.iter().all(|l| l.abs() < 0.04));
}

/// Loam 0.5 m deep over clay in humps of two crossing waves of 4 m and 10 m.
fn humps() -> MacroMap {
    let layers = Strata::new(&[(SoilKind::Loam, 12_500), (SoilKind::Clay, 50_000)]);
    let mut map = MacroMap::flat(0, layers);
    for tx in -1i64..=1 {
        for tz in -1i64..=1 {
            let mut tile = MacroTile::filled(map.node(0, 0));
            for (i, j) in (0i64..128).flat_map(|i| (0i64..128).map(move |j| (i, j))) {
                let gi = tx * 128 + i;
                let (a, b) = (gi.rem_euclid(2) * 35, ((gi.rem_euclid(5)) - 2).abs() * 22);
                if let (Some(c), Ok(e)) = (tile.cell_mut(i, j), i32::try_from(a + b)) {
                    c.elevation_mm = e;
                }
            }
            map.set_tile(tx, tz, tile);
        }
    }
    map
}
