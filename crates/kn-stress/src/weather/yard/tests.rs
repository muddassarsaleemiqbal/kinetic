use super::*;
use kn_weather_surface::Film;

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap()
}

/// A yard of roofs and sheds under `out` for six hours.
fn after(out: &Surroundings) -> [f64; 4] {
    let air = out.air;
    let roof = |paint| sheet(PANEL, paint, Base::Shut, air);
    let weather = crate::weather::Scenario::Clear.world(32, 7);
    let mut yard = Yard {
        at: (Meters::new(0.0), Meters::new(0.0)),
        roofs: vec![roof(BLACK), roof((0.85, 0.90)), roof(BLACK), roof(BLACK)],
        ways: Stretch {
            road: Surface::new(Column::road(air), Film::default()),
            bridge: Surface::new(Column::bridge(air), Film::default()),
            roofed: Surface::new(Column::road(air), Film::default()),
        },
        walled: Beside::new(
            &weather,
            Seconds::new(0.0),
            (Meters::new(4_000.0), Meters::new(4_000.0)),
            &Road::default(),
            wall(),
        ),
        sheet: sheet(ROOFING, SHEET, Base::Open { emissivity: SHEET.1 }, air),
        slab: Column::road(air),
        line: Vec::new(),
        row: Row::default(),
        post: Post::new(),
        tops: [Battered::new((SKIN, TOP), SCREEN); 2],
        cabs: [BLACK, WHITE].map(|paint| cab(paint, air)),
        blows: DVec3::ZERO,
        air: (air, out.wind),
        fittings: Fittings::new(air),
    };
    for _ in 0..360 {
        yard.pass(out, Seconds::new(60.0));
    }
    let mut t = yard.roofs.iter().map(|c| c.surface().to_celsius());
    [(); 4].map(|()| t.next().unwrap())
}

/// WTH-10's roof (α 0.85, ε 0.90, h 10 W/(m²·K), 900 W/m² of sun, 350 W/m² of sky, 30 °C air) stands at 68.48 °C here
/// too; a black one is hotter, and one in a shed cooler than both, the hotter with the doors shut.
#[test]
fn roofs_in_the_sun_stand_where_their_heat_balances() {
    let out = Surroundings {
        sunlight: WattsPerSquareMeter::new(900.0),
        longwave: WattsPerSquareMeter::new(350.0),
        air: celsius(30.0),
        vapour: Pascals::new(0.0),
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(2.4),
        rain: KilogramsPerSquareMeterSecond::new(0.0),
    };
    let [black, wth10, open, shut] = after(&out);
    assert!((wth10 - 68.48).abs() < 0.1, "{wth10} °C");
    assert!(black > wth10 && open > 30.0 && shut > open && wth10 > shut + 20.0, "{black} {wth10} {open} {shut}");
}

/// The shut shed's air, by hand: a 60 °C sheet and 20 °C slab and walls. Heat goes down at both flats (0.17) and across
/// at the walls (0.13): (1764.7 · 60 + 1764.7 · 20 + 2692.3 · 20) / 6221.7 = 31.35 °C.
#[test]
fn a_shut_sheds_air_is_where_its_faces_hold_it() {
    let air = shut_air(333.15, 293.15, 293.15) - 273.15;
    assert!((air - 31.35).abs() < 0.01, "{air} °C");
}

/// The lab's freezing rain comes down on its yard: in an hour glaze grows on the power line, whose span pulls harder and hangs
/// lower for it, and lies on the road; a crane's boom laid up beside it bears as thick a coat.
#[test]
fn freezing_rain_ices_the_line_and_the_road() {
    let bench = crate::weather::WeatherBench::Sky;
    let mut storm = bench.build(crate::weather::Scenario::FreezingRain);
    let (pull, sag) = (storm.yard().unwrap().line().pull, storm.yard().unwrap().line().sag);
    storm.skip_by(Seconds::new(3_600.0));
    let yard = storm.yard().unwrap();
    let after = yard.line();
    let (glaze, road) =
        (after.spans[1].glaze.value(), yard.readings().find(|s| s.item == Item::Bridge).unwrap().wet[1]);
    assert!(
        (1.0e-3..6.0e-3).contains(&glaze)
            && after.spans.iter().all(|s| !s.down)
            && after.poles.iter().all(|p| p.down.is_none()),
        "{glaze} m"
    );
    assert!(after.pull > pull && after.sag > 1.1 * sag && road > 100.0, "{after:?} {road}");
    let boom = yard.fittings().boom();
    println!("{boom:?}");
    assert!((boom.glaze.value() / glaze - 1.0).abs() < 0.1 && boom.ice.value() > 50.0, "{boom:?} against {glaze}");
    assert!(boom.wind[0].value() > boom.wind[1].value(), "{boom:?}");
}

/// A hailstorm let fall over the yard goes over in five minutes: its stones of up to 50 mm dent both pickups in the open, a few
/// of them past a millimetre; the wind that comes with it dents nothing.
#[test]
fn a_hailstorm_dents_the_pickups_in_the_open() {
    let weather = crate::weather::Scenario::Thunderstorm.world(32, 7);
    let at = (Meters::new(4_000.0), Meters::new(4_000.0));
    let mut storm = crate::weather::Storm::new(weather, crate::weather::Scenario::Thunderstorm.start()).with_yard(at);
    storm.let_fall();
    storm.skip_by(Seconds::new(600.0));
    let tops = storm.yard().unwrap().tops();
    assert!(tops.iter().all(|t| t.dents > 20 && t.deepest.value() > 1.0e-3), "{tops:?}");
    assert!(tops[0] != tops[1], "each its own stones");
}

/// Through a clear morning the road behind the wall to its east stays cooler than the open one until the sun stands over it, and at night warmer, when the wall takes some of the cold sky off it.
#[test]
fn a_road_behind_a_wall_stays_in_its_shade() {
    let at = (Meters::new(4_000.0), Meters::new(4_000.0));
    let scenario = crate::weather::Scenario::Clear;
    let mut storm = crate::weather::Storm::new(scenario.world(32, 7), scenario.start()).with_yard(at);
    let of = |storm: &crate::weather::Storm, item: Item| {
        storm.yard().unwrap().readings().find(|s| s.item == item).unwrap().surface.to_celsius()
    };
    let mut cooler = Vec::new();
    for _ in 0..24 {
        storm.skip_by(Seconds::new(3_600.0));
        let hour = storm.now().value().rem_euclid(86_400.0) / 3_600.0;
        cooler.push((hour, of(&storm, Item::Road), of(&storm, Item::Walled)));
    }
    cooler.iter().for_each(|(h, open, wall)| println!("{h:.1} h: {open:.1} °C and {wall:.1} behind the wall"));
    let gap = |from: f64, to: f64| {
        let within = cooler.iter().filter(|(h, ..)| (from..to).contains(h)).map(|(_, open, wall)| open - wall);
        within.fold([f64::INFINITY, f64::NEG_INFINITY], |[least, most], g| [least.min(g), most.max(g)])
    };
    assert!(gap(7.0, 11.0)[1] > 3.0 && gap(2.0, 4.0)[1] < -0.2, "{cooler:?}");
}
