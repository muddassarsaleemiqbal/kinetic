use kn_terrain_soil::SoilKind;
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::cave::cave_pass;
use crate::coord::{CellPos, PatchKey};
use crate::macro_tile::MacroMap;
use crate::parcel::advance_parcels;
use crate::patch::RoadFilm;
use crate::relax::relax_pass;
use crate::save::RegionKey;
use crate::strata::Strata;
use crate::world::World;

fn ground() -> MacroMap {
    MacroMap::flat(2_000, Strata::new(&[(SoilKind::Loam, 50_000), (SoilKind::Clay, 75_000)]))
}

/// A busy site: a trench across a region border, a dump on its lip, a parcel in the air.
fn site() -> World {
    let mut w = World::new(ground());
    for z in -10..10 {
        for x in 8188..8196 {
            let c = CellPos::new(x, z);
            w.set_bank(c, i32::try_from(w.solid_units(c) - 40_000).unwrap());
        }
    }
    assert!(w.deposit(CellPos::new(8200, 0), SoilKind::Sand, 2_000_000_000));
    let m = Meters::new;
    w.launch(SoilKind::Gravel, 7_777, [m(1020.0), m(4.0), m(0.3)], [1.0, 2.0, 0.0].map(MetersPerSecond::new));
    for _ in 0..5 {
        cave_pass(&mut w);
        relax_pass(&mut w);
        advance_parcels(&mut w, Seconds::new(1.0 / 240.0));
    }
    w
}

fn run(w: &mut World, steps: usize) {
    for _ in 0..steps {
        cave_pass(w);
        relax_pass(w);
        advance_parcels(w, Seconds::new(1.0 / 240.0));
    }
}

#[test]
fn a_restored_terrain_is_the_saved_one_bit_for_bit_and_goes_on_the_same() {
    let mut a = site();
    // Wet hard ground: the weather lays it once a second, and a world saved in between must not come back dry.
    let film = RoadFilm { water_nm: 400_000, ice_nm: 0, temperature_ck: 28_015 };
    let key = PatchKey::of(CellPos::new(8190, 0));
    a.patch_mut(key).unwrap().set_road(film);
    let bytes = a.save().unwrap();
    let mut b = World::restore(ground(), &bytes).unwrap();
    assert_eq!(a, b);
    assert_eq!(b.patch(key).unwrap().road(), film);
    run(&mut a, 400);
    run(&mut b, 400);
    assert_eq!(a, b);
    assert!(a.parcels().is_empty(), "the parcel never landed");
}

#[test]
fn untouched_ground_saves_as_nothing_and_a_trench_as_little() {
    let w = World::new(ground());
    assert!(w.save_region(RegionKey { x: 0, z: 0 }).unwrap().is_empty());
    // A 100 m trench, 1 m wide and 2.5 m deep (`terrain.md` §2.5: 45–120 KB compressed).
    let mut t = World::new(ground());
    for z in 0..8 {
        for x in 0..800 {
            let c = CellPos::new(x, z);
            t.set_bank(c, i32::try_from(t.solid_units(c) - 62_500).unwrap());
        }
    }
    let bytes = t.save_region(RegionKey { x: 0, z: 0 }).unwrap();
    eprintln!("100 m trench region: {} bytes", bytes.len());
    assert!(!bytes.is_empty() && bytes.len() < 120_000);
}

#[test]
fn a_region_reloaded_in_place_is_unchanged() {
    let mut w = site();
    let before = w.clone();
    for r in w.regions() {
        let bytes = w.save_region(r).unwrap();
        w.load_region(r, &bytes).unwrap();
    }
    assert_eq!(w, before);
}
