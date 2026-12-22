use kn_terrain_world::{CELL, CellPos, MacroMap, PatchKey, Strata, UNIT, World};
use kn_units::{MetersPerSecond, Seconds};

use crate::weather::{Weather, weather_tick};

/// Paving a patch wide that falls by `slope` along z, a rut 0.5 m wide and 10 mm deep down its middle.
fn worn(slope: f64) -> World {
    let mut world = World::new(MacroMap::flat(0, Strata::new(&[])));
    for z in 0..32 {
        for x in 0..32 {
            let down = slope * f64::from(z) * CELL.value() + if (14..19).contains(&x) { 0.01 } else { 0.0 };
            let units = i32::try_from(libm::round(-down / UNIT.value()).to_string().parse::<i64>().unwrap()).unwrap();
            world.set_bank(CellPos::new(i64::from(x), i64::from(z)), units);
        }
    }
    world
}

/// Half an hour of 30 mm/h, then an hour dry at 0.5 mm/h. In a level road 45 mm run into the 10 mm rut, which stands full and
/// dries by the half millimetre; down 3 % it carries, by hand, `(n R 28.6 / √S)^0.6` = 1.55 mm while it rains and is empty
/// ten minutes after. The road beside it holds the film alone.
#[test]
fn water_stands_in_a_worn_roads_ruts() {
    for (slope, raining, after) in [(0.0, 10.0, 9.5), (0.03, 1.55, 0.0)] {
        let mut world = worn(slope);
        let stood = |world: &World, x: i64| {
            let cell = CellPos::new(x, 16);
            f64::from(world.patch(PatchKey::of(cell)).unwrap().puddle_nm(cell).unwrap()) * 1e-6
        };
        let rain = Weather { rain: MetersPerSecond::new(30e-3 / 3_600.0), ..Weather::default() };
        let dry = Weather { evaporation: MetersPerSecond::new(0.5e-3 / 3_600.0), ..Weather::default() };
        (0..180).for_each(|_| drop(weather_tick(&mut world, &rain, Seconds::new(10.0))));
        let wet = [stood(&world, 16), stood(&world, 25)];
        (0..360).for_each(|_| drop(weather_tick(&mut world, &dry, Seconds::new(10.0))));
        println!("{slope}: {wet:?} mm, then {} mm", stood(&world, 16));
        assert!((wet[0] - raining).abs() < 0.1 && wet[1] == 0.0, "{wet:?}");
        assert!((stood(&world, 16) - after).abs() < 0.05, "{}", stood(&world, 16));
    }
}
