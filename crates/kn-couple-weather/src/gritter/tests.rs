use kn_physics::{BodyDesc, BodyId, Film, Material, Pose, Settings, Shape};
use kn_terrain::Terrain;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, PATCH_CELLS, PatchKey, Strata};
use kn_units::Seconds;
use kn_weather::Globe;
use kn_weather_surface::Road;
use kn_weather_synoptic::{Calendar, Ground, Settings as Weathers};

use super::*;

/// The road and the deck across it: patches of 4 m along `x` from 0 to 64 m and `z` from 0 to 8 m, the deck from 32 to 48 m.
const LONG: i64 = 16;
const DECK: DVec3 = DVec3::new(16.0, 0.3, 8.0);
/// The gritter's band, m, and its setting, kg/m².
const WIDE: f64 = 6.0;
const RATE: f64 = 0.02;
/// When the gritter goes out, in tens of minutes from the first: ten at night, the evening's rain over and frozen.
const GRITS: u32 = 60;

/// A frosty night of a hard winter on low ground, ten minutes at a time, from the fourth day's noon.
struct Night {
    weather: WeatherWorld,
    feed: Feed,
    spans: Spans,
    world: World,
    terrain: Terrain,
    deck: BodyId,
}

impl Night {
    fn new() -> Self {
        let ground = Ground { height: Meters::new(50.0), coast: Meters::new(60_000.0) };
        let settings = Weathers { calendar: Calendar { season_days: 20.0 }, ..Weathers::default() };
        let weather = WeatherWorld::new(settings, Globe::default(), 4, Meters::new(8_000.0), vec![ground; 16]);
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
        for n in 0..2 * LONG {
            terrain.make(PatchKey::of(CellPos::new(n / 2 * PATCH_CELLS, n % 2 * PATCH_CELLS)));
        }
        let mut world = World::new(Settings::default());
        let at = Pose::at(DVec3::new(40.0, -0.15, 4.0));
        let deck = world.add_body(&BodyDesc::fixed(Shape::cuboid(DECK), Material::CONCRETE, at)).unwrap();
        let feed = Feed::new(Meters::new(-12_000.0), Meters::new(12_000.0), Road::default());
        Self { weather, feed, spans: Spans::new(vec![deck]), world, terrain, deck }
    }

    /// The night at its `tens`th ten minutes.
    fn wait(&mut self, tens: u32) {
        let now = Seconds::new(3_600.0 * 84.0 + 600.0 * f64::from(tens));
        self.weather.skip(now, 1);
        self.feed.lay(&self.weather, now, &mut self.terrain);
        self.spans.lay(&self.weather, &mut self.feed, &mut self.world);
    }

    /// A gritter goes the road's length, a step at a time at 10 m/s, `hopper` of salt in it; what left it.
    fn grit(&mut self, hopper: f64) -> (f64, Gritter) {
        let kg = Kilograms::new;
        let mut gritter = Gritter::new(KilogramsPerSquareMeter::new(RATE), Meters::new(WIDE), kg(hopper));
        let step = 10.0 / 240.0;
        let (mut x, mut thrown) = (0.0, 0.0);
        while x < 64.0 - 1e-9 {
            x += step;
            let mut road =
                Gritted { weather: &self.weather, feed: &mut self.feed, spans: &mut self.spans, world: &self.world };
            let at = (DVec3::new(x - 0.25, 0.0, 4.0), DVec3::Z);
            thrown += gritter.go(Meters::new(step), at, &mut road).value();
        }
        (thrown, gritter)
    }

    /// The salt on the deck and on the ground, kg.
    fn salt(&self) -> [f64; 2] {
        let deck = self.spans.salted(self.deck).map_or(0.0, |s| s.film().salt.value() * DECK.x * DECK.z);
        let patch = |n: i64| {
            let at = |k: i64| Meters::new(4.0 * f64::from(i32::try_from(k).unwrap()) + 2.0);
            self.feed.salted(at(n / 2), at(n % 2)).map_or(0.0, |s| s.film().salt.value() * 16.0)
        };
        [deck, (0..2 * LONG).map(patch).sum()]
    }

    fn film(&self) -> Film {
        self.world.film(self.deck).unwrap()
    }
}

/// 20 g/m² over 6 m by 64 m is 7.68 kg: a quarter of it on the deck, which is a quarter of the way, and the rest on the
/// road's patches, none on the ground under the deck. A hopper with 3 kg throws those and no more.
#[test]
fn a_gritter_lays_what_it_is_set_to_on_the_road_and_on_the_bridge() {
    let mut night = Night::new();
    night.wait(0);
    let (thrown, gritter) = night.grit(500.0);
    let [deck, road] = night.salt();
    println!("{thrown:.3} kg: {deck:.3} on the deck, {road:.3} on the road");
    let whole = RATE * WIDE * 64.0;
    assert!((thrown / whole - 1.0).abs() < 0.01 && (gritter.hopper.value() + thrown - 500.0).abs() < 1e-9);
    assert!((deck + road - thrown).abs() < 1e-9 && (deck / (0.25 * whole) - 1.0).abs() < 0.05);
    let mut other = Night::new();
    other.wait(0);
    let (thrown, gritter) = other.grit(3.0);
    assert!((thrown - 3.0).abs() < 1e-9 && gritter.hopper.value().abs() < 1e-9);
}

/// To throw 3 m each way from half a metre up, `t` = √(2 × 0.5 / 9.80665) = 0.3193 s in the air, the salt leaves at 9.395 m/s: a
/// disc of 0.25 m turns at 37.58 rad/s, 359 a minute.
#[test]
fn the_disc_turns_as_fast_as_its_band_is_wide() {
    let gritter = Gritter::new(KilogramsPerSquareMeter::new(RATE), Meters::new(WIDE), Kilograms::new(1.0));
    let spins = gritter.spins(Meters::new(0.25), Meters::new(0.5)).value();
    assert!((spins - 37.58).abs() < 0.01, "{spins}");
}

/// Rain in the evening, a night down to −8 °C and a thaw at noon. The ground under the road warms it clear while the bridge, with air
/// on both its faces, still has its ice; gritted that night its deck is wet by then and no more. (Gritted before the evening's
/// rain, it is as icy as the other: the rain washes the salt off.)
#[test]
fn a_bridge_keeps_its_ice_after_the_road_has_thawed_unless_it_was_gritted() {
    let (mut bare, mut gritted) = (Night::new(), Night::new());
    let (mut froze, mut longer) = (false, 0);
    for tens in 0..=144 {
        bare.wait(tens);
        gritted.wait(tens);
        if tens == GRITS {
            let _ = gritted.grit(500.0);
        }
        let road = bare.terrain.world().patch(PatchKey::of(CellPos::new(0, 0))).unwrap().road();
        let (deck, salted) = (bare.film(), gritted.film());
        froze |= road.ice_nm > 300_000;
        if froze && road.ice_nm == 0 && deck.iced > 0.2 {
            println!(
                "{tens}: road {:.2} °C; deck {deck:?}, gritted {salted:?}",
                f64::from(road.temperature_ck) / 100.0 - 273.15
            );
            assert!(salted.iced < 0.05 && salted.wet > 0.5, "{salted:?}");
            longer += 1;
        }
    }
    assert!(longer >= 2, "for {longer} tens of minutes");
}
