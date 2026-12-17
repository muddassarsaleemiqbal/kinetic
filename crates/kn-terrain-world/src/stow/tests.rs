use kn_terrain_soil::SoilKind;
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::cave::cave_pass;
use crate::coord::CellPos;
use crate::macro_tile::MacroMap;
use crate::parcel::advance_parcels;
use crate::relax::relax_pass;
use crate::save::RegionKey;
use crate::strata::Strata;
use crate::world::World;

fn ground() -> MacroMap {
    MacroMap::flat(2_000, Strata::new(&[(SoilKind::Loam, 50_000), (SoilKind::Clay, 75_000)]))
}

/// A trench across the border of regions 0 and 1, a dump on its lip and a parcel thrown, all settled: four regions
/// hold patches, and nothing is moving.
fn settled() -> World {
    let mut w = World::new(ground());
    for z in -10..10 {
        for x in 8188..8196 {
            let c = CellPos::new(x, z);
            w.set_bank(c, i32::try_from(w.solid_units(c) - 40_000).unwrap());
        }
    }
    assert!(w.deposit(CellPos::new(8200, 0), SoilKind::Sand, 2_000_000));
    let m = Meters::new;
    w.launch(SoilKind::Gravel, 7_777, [m(1020.0), m(4.0), m(0.3)], [1.0, 2.0, 0.0].map(MetersPerSecond::new));
    for _ in 0..2_000 {
        cave_pass(&mut w);
        relax_pass(&mut w);
        advance_parcels(&mut w, Seconds::new(1.0 / 240.0));
        if w.active_count() == 0 && w.unstable_count() == 0 && w.parcels().is_empty() {
            return w;
        }
    }
    panic!("the site never settled");
}

#[test]
fn a_region_put_away_keeps_its_soil_in_the_ledger_and_comes_back_bit_for_bit() {
    let mut w = settled();
    let before = w.clone();
    let regions = w.regions();
    assert_eq!(regions.len(), 4, "{regions:?}");
    let (total, dug) = (w.total(), w.dug().unwrap());
    assert!(dug.total() > 0 && total.total() > 0);
    for &r in &regions {
        assert!(w.stow(r, 7).unwrap(), "{r:?} did not go");
    }
    assert_eq!((w.patch_count(), w.block_count()), (0, 0));
    assert!(w.stowed_bytes() > 0);
    // The ledger counts the soil away from what each region held.
    assert_eq!((w.total(), w.dug().unwrap()), (total, dug));
    // A full save keeps them away, and restores them so.
    let restored = World::restore(ground(), &w.save().unwrap()).unwrap();
    assert_eq!(restored, w);
    for &r in &regions {
        assert_eq!(w.unstow(r).unwrap(), Some(7));
    }
    assert_eq!(w, before);
}

#[test]
fn a_busy_region_and_its_neighbours_stay() {
    let mut w = settled();
    // Soil dropped in region 1 wakes its blocks: neither it nor region 0 beside it may go.
    assert!(w.deposit(CellPos::new(8300, 0), SoilKind::Sand, 1_000));
    assert!(!w.stow(RegionKey { x: 1, z: 0 }, 0).unwrap());
    assert!(!w.stow(RegionKey { x: 0, z: 0 }, 0).unwrap());
    // Untouched ground holds nothing to put away.
    assert!(!w.stow(RegionKey { x: 9, z: 9 }, 0).unwrap());
}

#[test]
fn a_change_reaching_into_a_region_away_brings_it_back_first() {
    let mut kept = settled();
    let mut away = kept.clone();
    let r = RegionKey { x: 1, z: 0 };
    assert!(away.stow(r, 3).unwrap());
    let cell = CellPos::new(8300, 5);
    for w in [&mut kept, &mut away] {
        w.set_bank(cell, i32::try_from(w.solid_units(cell) - 5_000).unwrap());
    }
    assert!(!away.is_stowed(r));
    assert_eq!(away.take_strays(), vec![(r, 3)]);
    assert_eq!(away, kept);
}
