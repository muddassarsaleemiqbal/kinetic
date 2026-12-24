//! The site's crew worked alone, and the whole site set going.

use super::*;

/// One excavator and its truck on the site's ground.
fn alone() -> Site {
    let mut world = World::new(Settings::default());
    let map = ground(1);
    let (crew, _) = crew(&mut world, &map, (1, 0.0)).unwrap();
    let mut terrain = Terrain::new(map);
    trench::pit(&mut terrain, &[0.0]);
    press_grounds(&mut terrain, &[(ROAD, VERGE)], ROLLED);
    Site::new(world, terrain, rain(), vec![Box::new(crew)])
}

/// The excavator fills its bucket and tips it into the truck beside it, each on its own engine: the truck holds what the
/// bucket held, to the last tick, and still stands at the chute on its brakes.
#[test]
fn an_excavator_tips_its_first_bucketful_into_its_truck() {
    let mut site = alone();
    let mut full = 0.0_f64;
    for frame in 0..1800 {
        let _ = site.frame();
        full = full.max(site.carried());
        let now = site.describe().join("");
        assert!(!now.contains("unsolved"), "{frame}: {now}");
        if now.contains("load 0 kg") && !now.contains("loading, 0 kg") {
            break;
        }
    }
    let now = site.describe().join("");
    assert!(site.balanced(), "the soil's ledger: {now}");
    assert!(full > 600.0 && (site.carried() - full).abs() < 0.02 * full, "dug {full} kg, carries {}", site.carried());
    // A little of it runs over the bucket's lip on the way, 0.2 to 1.3 % of it from sixteen starts (decisions §1444).
    let (_, load) = now.split_once("loading, ").unwrap();
    let load: f64 = load.split_once(" kg").unwrap().0.parse().unwrap();
    assert!((0.97 * full..=full + 0.5).contains(&load), "{full} kg: {now}");
}

/// Every machine of the site sets off on its own engine: in 5 s the excavators have their teeth in the bank, the dozers
/// have the first slice of their heaps before their blades as C2's does and go on with it, the tractors go forward, every
/// pickup holds its loop's 5 m/s in ruts a few centimetres deep, and no soil is lost.
#[test]
fn every_machine_of_the_site_sets_off_on_its_engine() {
    let mut scene = Scene::new(1).unwrap();
    assert_eq!(scene.site.machines(), 4 + 4 + 4 + 20);
    for _ in 0..300 {
        let _ = scene.site.frame();
    }
    let r = scene.reading();
    assert!(r.diggers.iter().all(|d| d.unsolved == 0 && d.rpm > 1600.0 && d.tilt < 0.05), "{:?}", r.diggers);
    assert!(
        r.dozers.iter().all(|d| d.leg == 0 && d.at.x > 3.0 && d.push > 5e4 && d.power.is_some_and(|p| p.unsolved == 0)),
        "{:?}",
        r.dozers
    );
    assert!(r.tractors.iter().all(|t| t.speed > 0.5 && t.power.is_some()), "{:?}", r.tractors);
    assert!(r.pickups.iter().all(|p| (4.0..5.6).contains(&p.speed) && p.power.is_some()), "{:?}", r.pickups);
    assert!(scene.site.balanced(), "the soil's ledger");
}
