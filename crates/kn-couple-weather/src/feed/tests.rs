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
        feed.lay_snow(key, world.patch_mut(key).unwrap(), cover, air);
    };
    let depths = |world: &World| [plain, ploughed, packed].map(|c| depth(world, c));
    lay(&mut world, &snow(50.0, 150.0), &mut feed);
    assert_eq!(depths(&world), [50, 50, 50]);
    world.patch_mut(key).unwrap().set_snow(ploughed, SnowCover::default());
    world.pack_snow(packed, KilogramsPerCubicMeter::new(550.0), 0);
    lay(&mut world, &snow(66.5, 9.5 / 0.0665), &mut feed);
    assert_eq!(depths(&world), [66, 26, 40]);
    lay(&mut world, &snow(0.0, 150.0), &mut feed);
    assert_eq!(depths(&world), [0, 0, 1]);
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

/// Loose snow on a summer day's ground, no pack left on it, melts by 4 mm of water a day for each degree over freezing: over
/// two hours as the weather's own air at the place stands, to 1 %.
#[test]
fn a_ploughed_bank_melts_by_the_degree_day() {
    use kn_terrain::{Commit, Edit, Weather};
    use kn_weather::Globe;
    use kn_weather_synoptic::{Calendar, Ground, Settings};
    let ground = Ground { height: Meters::new(20.0), coast: Meters::new(30_000.0) };
    let settings = Settings { calendar: Calendar { season_days: 1.0 }, ..Settings::default() };
    let mut weather = WeatherWorld::new(settings, Globe::default(), 16, Meters::new(8_000.0), vec![ground; 256]);
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let cell = CellPos::new(3, 5);
    let edit = Edit::Deposit { cell, kind: SoilKind::Snow, ticks: 400_000 };
    let _ = terrain.step(vec![Commit { body: 0, sub: 0, edit }], &Weather::default(), Seconds::new(1.0 / 240.0));
    terrain.make(PatchKey::of(cell));
    let mut feed = Feed::new(Meters::new(-60_000.0), Meters::new(60_000.0), Road::default());
    let snow = |t: &Terrain| f64::from(u32::try_from(t.world().total().ticks(SoilKind::Snow)).unwrap());
    let start = 60.0 * 3_600.0;
    let mut want = 0.0;
    for minute in 0..=120_u32 {
        let now = Seconds::new(start + 60.0 * f64::from(minute));
        weather.skip(now, 1);
        let (east, north) = feed.place(Meters::new(2.0), Meters::new(2.0));
        let air = weather.weather(east, north).unwrap().temperature.value();
        feed.lay(&weather, now, &mut terrain);
        if minute > 0 {
            want += 4.0 / 86_400.0 * (air - 273.15) * 60.0 * CELL.value() * CELL.value();
        }
    }
    let melted = (400_000.0 - snow(&terrain)) * 625e-9;
    println!("{:.3} g melted, {:.3} g by hand", melted * 1e3, want * 1e3);
    assert!(want > 0.0 && (melted / want - 1.0).abs() < 0.01, "{melted} kg against {want}");
}

/// Over ten days of the seed's weather a wheel's 3 cm rut loses what the rain that beat its cell comes to by the soil's own
/// law, and a patch made on the last of them keeps its rut: it missed no rain of its own.
#[test]
fn a_rut_fades_under_the_weathers_own_rain() {
    use kn_terrain::{Commit, Edit, Weather};
    use kn_weather::Globe;
    use kn_weather_synoptic::{Ground, Settings};
    let ground = Ground { height: Meters::new(20.0), coast: Meters::new(30_000.0) };
    let mut weather =
        WeatherWorld::new(Settings::default(), Globe::default(), 8, Meters::new(16_000.0), vec![ground; 64]);
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, 125_000)])));
    let rut = |terrain: &mut Terrain, first: i64| {
        let cells = (-8..41).flat_map(|z| [15, 16].map(|x| CellPos::new(first + x, z)));
        let cut = |(n, cell): (u32, CellPos)| Commit { body: 1, sub: n, edit: Edit::Bank { cell, units: -750 } };
        let _ = terrain.step((0..).zip(cells).map(cut).collect(), &Weather::default(), Seconds::new(1.0 / 240.0));
    };
    let deep = |t: &Terrain, first: i64| {
        let at = |x: i64| t.world().surface(CellPos::new(first + x, 16));
        0.5 * (at(11) + at(20)) - 0.5 * (at(15) + at(16))
    };
    let mut feed = Feed::new(Meters::new(-60_000.0), Meters::new(60_000.0), Road::default());
    rut(&mut terrain, 0);
    for hour in 0..240_u32 {
        let now = Seconds::new(3600.0 * f64::from(hour));
        weather.skip(now, 1);
        feed.lay(&weather, now, &mut terrain);
    }
    rut(&mut terrain, 320);
    let now = Seconds::new(3600.0 * 240.0);
    weather.skip(now, 1);
    feed.lay(&weather, now, &mut terrain);
    let (east, north) = feed.place(Meters::new(2.0), Meters::new(2.0));
    let beaten = weather.cover(east, north).unwrap().beaten;
    let (old, new) = (deep(&terrain, 0) / 0.03, deep(&terrain, 320) / 0.03);
    println!("{beaten:.1} mm of beating rain: {old:.3} of the rut left; the new one {new:.3}");
    assert!(beaten > 10.0 && old < 0.95 && (new - 1.0).abs() < 1e-6, "{beaten} mm, {old}, {new}");
}

/// A hard winter's days by the hour on a site of ours.
fn winter() -> (WeatherWorld, Feed, Terrain) {
    use kn_weather::Globe;
    use kn_weather_synoptic::{Calendar, Ground, Settings};
    let ground = Ground { height: Meters::new(300.0), coast: Meters::new(60_000.0) };
    let settings = Settings { calendar: Calendar { season_days: 20.0 }, ..Settings::default() };
    let weather = WeatherWorld::new(settings, Globe::default(), 16, Meters::new(8_000.0), vec![ground; 256]);
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    for x in 0..8 {
        terrain.make(PatchKey::of(CellPos::new(x * PATCH_CELLS, 0)));
    }
    (weather, Feed::new(Meters::new(-60_000.0), Meters::new(60_000.0), Road::default()), terrain)
}

/// A thaw, then a frosty night under a clearing sky, ten minutes at a time. The wet road freezes and takes hoarfrost; the road
/// under a canopy, where no rain fell and no sky draws its heat, stays bare; and a patch the gritter has been over, 20 g/m² at
/// dusk, has a brine of 5 % that freezes at −3 °C, and stronger as ice leaves it: at dawn, at −5.4 °C, what is left of it holds the
/// 5.4/66 of salt by weight that freezes there, and is still wet.
#[test]
fn a_winters_night_ices_the_road_but_not_under_a_canopy_or_where_salt_lies() {
    use kn_terrain_world::Roof;
    let (mut weather, mut feed, mut terrain) = winter();
    terrain.set_roofs(vec![Roof::new([10.0, 2.0], [4.0, 4.0], 0.0, Meters::new(4.0))]);
    let gritted = (Meters::new(26.0), Meters::new(2.0));
    for tens in 0..=144_u32 {
        let now = Seconds::new(3_600.0 * 150.0 + 600.0 * f64::from(tens));
        weather.skip(now, 1);
        if tens == 72 {
            feed.salt(&weather, gritted, KilogramsPerSquareMeter::new(0.02));
        }
        feed.lay(&weather, now, &mut terrain);
    }
    let film =
        |x: f64| terrain.world().patch(PatchKey::of(CellPos::under(Meters::new(x), Meters::new(2.0)))).unwrap().road();
    let [open, roofed, salted] = [2.0, 10.0, 26.0].map(film);
    assert!(open.ice_nm > 300_000 && open.temperature_ck < 27_000, "{open:?}");
    assert_eq!((roofed.ice_nm, roofed.water_nm), (0, 0));
    let brine = feed.salted(gritted.0, gritted.1).unwrap().film();
    let hand = 66.0 * 0.02 / (273.15 - f64::from(salted.temperature_ck) / 100.0) - 0.02;
    assert!((brine.water.value() / hand - 1.0).abs() < 0.01 && hand > 0.2, "{hand} kg/m² in {brine:?}");
    assert!(f64::from(salted.ice_nm) < 0.6 * f64::from(open.ice_nm), "{salted:?} {open:?}");
}

/// Snow falls past a canopy and not under it, but for its windward edge; where it has blown in it melts with the rest.
#[test]
fn a_roof_keeps_the_snow_off() {
    use kn_terrain_world::Roof;
    let mut world = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 25_000)])));
    let key = PatchKey::of(CellPos::new(0, 0));
    world.set_bank(CellPos::new(3, 4), 0);
    // Over x of 1 m to 3 m, 1.2 m up; the wind of 0.6 m/s toward x blows the flakes in by 0.6 m.
    let roofs = [Roof::new([2.0, 2.0], [1.0, 9.0], 0.0, Meters::new(1.2))];
    let mut feed = Feed::new(Meters::new(-500.0), Meters::new(500.0), Road::default());
    let mut lay = |cover: &Cover| {
        let patch = world.patch_mut(key).unwrap();
        feed.lay_under(key, patch, (cover, Kelvin::new(268.15).unwrap()), |p, c| kept(&roofs, p, c, [0.5, 0.0]));
        [4, 10, 13, 23, 26, 30].map(|x| patch.snow_mm(CellPos::new(x, 9)).unwrap())
    };
    assert_eq!(lay(&snow(50.0, 150.0)), [50, 50, 0, 0, 0, 50]);
    assert_eq!(lay(&snow(0.0, 150.0)), [0; 6]);
}
