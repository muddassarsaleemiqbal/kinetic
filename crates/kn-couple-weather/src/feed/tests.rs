use super::*;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata, World};
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeter};
use kn_weather_surface::Snowpack;

fn snow(mm: f64) -> Cover {
    Cover {
        snow: Snowpack {
            water: KilogramsPerSquareMeter::new(mm * 0.2),
            density: KilogramsPerCubicMeter::new(200.0),
            ..Snowpack::default()
        },
        ..Cover::default()
    }
}

fn depth(world: &World, cell: CellPos) -> u16 {
    world.patch(PatchKey::of(cell)).and_then(|p| p.snow_mm(cell)).unwrap()
}

/// The feed lays the weather's depth into every cell, then only its change: a cell cleared to the ground fills by
/// the 10 mm that fell after, and every cell thaws to bare ground with the pack. Exact in millimetres.
#[test]
fn snow_is_laid_by_its_change_and_a_cleared_cell_refills() {
    let mut world = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 25_000)])));
    let (plain, ploughed) = (CellPos::new(3, 4), CellPos::new(5, 4));
    world.set_bank(plain, 0);
    let key = PatchKey::of(plain);
    let mut feed = Feed::new(Meters::new(-500.0), Meters::new(500.0), Road::default());
    let air = Kelvin::new(268.15).unwrap();
    let lay = |world: &mut World, cover: &Cover, feed: &mut Feed| {
        feed.lay_patch(key, world.patch_mut(key).unwrap(), cover, air);
    };
    lay(&mut world, &snow(50.0), &mut feed);
    assert_eq!((depth(&world, plain), depth(&world, ploughed)), (50, 50));
    world.patch_mut(key).unwrap().set_snow_mm(ploughed, 0);
    lay(&mut world, &snow(60.0), &mut feed);
    assert_eq!((depth(&world, plain), depth(&world, ploughed)), (60, 10));
    lay(&mut world, &snow(0.0), &mut feed);
    assert_eq!((depth(&world, plain), depth(&world, ploughed)), (0, 0));
    assert_eq!(world.patch(key).unwrap().road().temperature_ck, 26_815);
    assert_eq!(feed.laid().get(&key), Some(&0));
}

/// The weather's map lies with its south-west corner at the terrain's (−500 m, 500 m): the terrain's origin is
/// 500 m east and 500 m north of it, and a point 100 m further south is 400 m north.
#[test]
fn the_maps_lie_on_each_other() {
    let feed = Feed::new(Meters::new(-500.0), Meters::new(500.0), Road::default());
    assert_eq!(feed.place(Meters::new(0.0), Meters::new(0.0)), (Meters::new(500.0), Meters::new(500.0)));
    assert_eq!(feed.place(Meters::new(20.0), Meters::new(100.0)), (Meters::new(520.0), Meters::new(400.0)));
}
