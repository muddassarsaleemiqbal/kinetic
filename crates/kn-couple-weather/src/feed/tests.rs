use super::*;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata, World};
use kn_weather_surface::Snowpack;

fn snow(mm: f64, density: f64) -> Cover {
    let snow = Snowpack {
        water: KilogramsPerSquareMeter::new(mm * 1e-3 * density),
        density: KilogramsPerCubicMeter::new(density),
        ..Snowpack::default()
    };
    Cover { snow, ..Cover::default() }
}

fn depth(world: &World, cell: CellPos) -> u16 {
    world.patch(PatchKey::of(cell)).and_then(|p| p.snow_mm(cell)).unwrap()
}

/// The feed lays the weather's pack into every cell, 50 mm at 150 kg/m³ (7.5 kg/m²), then only what it does: 2 kg/m² fall
/// at −5 °C, at 67.92 + 51.25 e^(−5/2.59) = 75.35 kg/m³, 26 mm, while the pack settles to 40 mm under them. A cell cleared
/// to the ground fills by those 26 mm; one packed to 550 (14 mm) does not settle, and takes them on top, 40 mm. In the
/// thaw each loses 9.5 kg/m², so the packed one, which holds a rounding more, keeps a millimetre.
#[test]
fn a_disturbed_cell_takes_what_the_weathers_pack_does() {
    let mut world = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 25_000)])));
    let [plain, ploughed, packed] = [3, 5, 7].map(|x| CellPos::new(x, 4));
    world.set_bank(plain, 0);
    let key = PatchKey::of(plain);
    let mut feed = Feed::new(Meters::new(-500.0), Meters::new(500.0), Road::default());
    let air = Kelvin::new(268.15).unwrap();
    let lay = |world: &mut World, cover: &Cover, feed: &mut Feed| {
        feed.lay_patch(key, world.patch_mut(key).unwrap(), cover, air);
    };
    let depths = |world: &World| [plain, ploughed, packed].map(|c| depth(world, c));
    lay(&mut world, &snow(50.0, 150.0), &mut feed);
    assert_eq!(depths(&world), [50, 50, 50]);
    world.patch_mut(key).unwrap().set_snow(ploughed, SnowCover::default());
    world.pack_snow(packed, KilogramsPerCubicMeter::new(550.0));
    lay(&mut world, &snow(66.5, 9.5 / 0.0665), &mut feed);
    assert_eq!(depths(&world), [66, 26, 40]);
    lay(&mut world, &snow(0.0, 150.0), &mut feed);
    assert_eq!(depths(&world), [0, 0, 1]);
    assert_eq!(world.patch(key).unwrap().road().temperature_ck, 26_815);
    assert_eq!(feed.laid().get(&key), Some(&SnowCover::default()));
}

/// The weather's map lies with its south-west corner at the terrain's (−500 m, 500 m): the terrain's origin is
/// 500 m east and 500 m north of it, and a point 100 m further south is 400 m north.
#[test]
fn the_maps_lie_on_each_other() {
    let feed = Feed::new(Meters::new(-500.0), Meters::new(500.0), Road::default());
    assert_eq!(feed.place(Meters::new(0.0), Meters::new(0.0)), (Meters::new(500.0), Meters::new(500.0)));
    assert_eq!(feed.place(Meters::new(20.0), Meters::new(100.0)), (Meters::new(520.0), Meters::new(400.0)));
}
