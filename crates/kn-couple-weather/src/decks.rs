//! The weather on the decks things stand on: truck beds, trailers, steel plates, a crane's walkways. Each keeps the film a
//! road cell does ([`Cover`]: rain wets it, it drains and dries, and black ice forms on it as the air freezes), and the
//! water and ice standing on it reach the world as the body's [`Film`], so a load slides on an iced bed.
//!
//! A deck's water or ice counts whole at half its texture's depth, where its peaks no longer stand through it: the depth
//! `kn-tyre` reads ice on a road by. What a load covers is taken to be as wet as the rest: water creeps under it.
//!
//! A bridge's deck is a road over open air ([`Spans`]): the bridge surface of the weather cell it stands in
//! ([`crate::roads`]), which freezes before the road that leads to it. One that a gritter has gone over ([`crate::Gritter`]) has
//! a surface of its own until its salt is washed off.

use std::collections::BTreeMap;

use kn_math::DVec3;
use kn_physics::{BodyId, Film, World};
use kn_units::{Kilograms, KilogramsPerSquareMeter, Meters, Seconds};
use kn_weather::WeatherWorld;
use kn_weather::ground::{Cover, Sky};
use kn_weather_surface::{Film as WeatherFilm, Road};
use kn_weather_synoptic::Sample;

use crate::Feed;
use crate::roads::Surface;

/// How far a share of a film changes before the world is told, so that a load standing in the rain is not woken by every
/// drop.
const TOLD: f64 = 0.02;
/// Water's and ice's densities, kg/m³.
const WATER: f64 = 1000.0;
const ICE: f64 = 917.0;
/// How far over and under a deck's top salt is thrown from still lands on it, m.
const FALLS: f64 = 1.0;

/// One body under the sky.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Deck {
    /// The body.
    pub body: BodyId,
    /// How its top holds and sheds water: a tread plate's 1 to 2 mm of texture, a smooth sheet's 0.1 mm.
    pub surface: Road,
    /// The water, ice, salt and snow on it.
    pub cover: Cover,
}

/// The bodies under the sky.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Decks {
    /// Each body.
    pub list: Vec<Deck>,
}

/// The bridge decks that wheels run on, by body.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spans {
    /// Each deck's body.
    pub list: Vec<BodyId>,
    /// The decks that salt lies on, which go their own way until it is washed off.
    #[serde(default)]
    salted: BTreeMap<BodyId, Surface>,
    /// When they were last stepped.
    #[serde(default)]
    clock: Option<Seconds>,
}

/// The shares under water and under ice of a surface whose texture is `texture`, `film` and `frost` lying on it.
fn shares(texture: Meters, film: &WeatherFilm, frost: KilogramsPerSquareMeter) -> [f64; 2] {
    let half = 0.5 * kn_math::det::max(texture.value(), 1e-5);
    [film.water.value() / WATER, (film.ice + frost).value() / ICE].map(|depth| smooth(depth / half))
}

/// Tells `world` that `body` is `wet` and `iced`, if either has changed enough to matter.
fn tell(world: &mut World, body: BodyId, was: Film, [wet, iced]: [f64; 2]) {
    let far = |a: f64, b: f64| (a - b).abs() > TOLD || (a != b && (b == 0.0 || b == 1.0));
    if far(was.wet, wet) || far(was.iced, iced) {
        world.set_film(body, Film { wet, iced, ..was });
    }
}

/// A smooth step from 0 at `x ≤ 0` to 1 at `x ≥ 1`.
fn smooth(x: f64) -> f64 {
    let x = kn_math::det::clamp(x, 0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

impl Deck {
    /// A dry, clean deck.
    #[must_use]
    pub fn new(body: BodyId, surface: Road) -> Self {
        Self { body, surface, cover: Cover::default() }
    }

    /// The shares of its surface under water and under ice.
    #[must_use]
    pub fn shares(&self) -> [f64; 2] {
        shares(self.surface.texture, &self.cover.film, KilogramsPerSquareMeter::new(0.0))
    }
}

impl Spans {
    /// The decks `list`, bare of salt.
    #[must_use]
    pub fn new(list: Vec<BodyId>) -> Self {
        Self { list, ..Self::default() }
    }

    /// Lays the bridge surface of `feed`'s roads under `weather`, as they were last stepped, on every deck in `world`, whose
    /// terrain the feed lays its weather on; a salted deck has its own. A deck whose body is gone is dropped.
    pub fn lay(&mut self, weather: &WeatherWorld, feed: &mut Feed, world: &mut World) {
        let now = feed.clock();
        let dt = now.zip(self.clock).map_or(Seconds::new(0.0), |(now, before)| now - before);
        self.clock = now;
        let Self { list, salted, .. } = self;
        list.retain(|&body| {
            let (Some(was), Some(pose)) = (world.film(body), world.pose(body)) else {
                salted.remove(&body);
                return false;
            };
            let place = feed.place(Meters::new(pose.position.x), Meters::new(pose.position.z));
            if let Some(surface) = salted.get_mut(&body)
                && !surface.step_salted(feed.roads().road(), (weather, now.unwrap_or_default()), dt, place)
            {
                salted.remove(&body);
            }
            let texture = feed.roads().road().texture;
            let bridge = salted.get(&body).or_else(|| Some(&feed.roads().at(weather, place.0, place.1)?.bridge));
            if let Some(surface) = bridge {
                tell(world, body, was, shares(texture, surface.film(), surface.frost()));
            }
            true
        });
    }

    /// The deck whose top lies at `at`, or a little under or over it.
    #[must_use]
    pub fn under(&self, world: &World, at: DVec3) -> Option<BodyId> {
        let (from, to) = (at + DVec3::Y * FALLS, at - DVec3::Y * FALLS);
        self.list.iter().copied().find(|&body| world.face(body).is_some_and(|face| face.met(from, to).is_some()))
    }

    /// Strews `salt` over the deck `body`, whose brine runs over all of it. False, and nothing strewn, where it is none of
    /// these.
    pub fn strew(
        &mut self,
        weather: &WeatherWorld,
        feed: &mut Feed,
        (world, body): (&World, BodyId),
        salt: Kilograms,
    ) -> bool {
        let (true, Some(shape), Some(pose)) = (self.list.contains(&body), world.shape(body), world.pose(body)) else {
            return false;
        };
        let (east, north) = feed.place(Meters::new(pose.position.x), Meters::new(pose.position.z));
        let Some(stretch) = feed.roads().at(weather, east, north) else { return false };
        let half = shape.local_half_extents();
        let area = kn_math::det::max(4.0 * half.x * half.z, 1e-6);
        let surface = self.salted.entry(body).or_insert_with(|| stretch.bridge.clone());
        surface.strew(KilogramsPerSquareMeter::new(salt.value() / area));
        true
    }

    /// The surface of the deck `body`, where salt still lies on it.
    #[must_use]
    pub fn salted(&self, body: BodyId) -> Option<&Surface> {
        self.salted.get(&body)
    }
}

impl Decks {
    /// `dt` of `weather` under `sky` on every deck, told to `world`, whose bodies keep what grease they have. A deck whose
    /// body is gone is dropped.
    pub fn step(&mut self, weather: &Sample, sky: &Sky, dt: Seconds, world: &mut World) {
        self.list.retain_mut(|d| {
            let Some(was) = world.film(d.body) else { return false };
            d.cover.step(weather, sky, &d.surface, dt);
            tell(world, d.body, was, d.shares());
            true
        });
    }
}

#[cfg(test)]
mod tests {
    use kn_math::{DQuat, DVec3};
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape};
    use kn_units::WattsPerSquareMeter;
    use kn_weather_synoptic::PrecipKind;

    use super::*;
    use crate::testing::sample;

    /// A tipper's steel bed at 12° carries a pallet of steel through an evening: it holds dry, and holds in the rain as wet
    /// steel still grips; the rain stops, the air falls to −4 °C and the film freezes, and the load slides off. A
    /// second bed under the same weather but warm dries again.
    #[test]
    fn a_load_slides_off_its_bed_as_the_rain_on_it_freezes() {
        let mut w = World::new(Settings::default());
        let turn = DQuat::from_rotation_z(-0.21);
        let bed = Shape::cuboid(DVec3::new(6.0, 0.1, 2.4));
        let mut made = |z: f64| {
            let at = Pose::new(DVec3::Z * z, turn);
            let bed = w.add_body(&BodyDesc::fixed(bed, Material::STEEL, at)).unwrap();
            let load = Shape::cuboid(DVec3::new(1.2, 0.3, 0.8));
            let on = at.compose(&Pose::at(DVec3::new(-2.0, 0.2, 0.0)));
            (bed, w.add_body(&BodyDesc::dynamic(load, Material::STEEL, on)).unwrap())
        };
        let ((cold, slides), (warm, holds)) = (made(0.0), made(4.0));
        let plate = Road { texture: Meters::new(0.0005), drain_length: Meters::new(6.0), slope: 0.21 };
        let [mut freezing, mut drying] = [cold, warm].map(|b| Decks { list: vec![Deck::new(b, plate)] });
        let from = [slides, holds].map(|b| w.pose(b).unwrap().position);
        let mut minute = |now: [Sample; 2], w: &mut World| {
            let day = Sky { sunlight: WattsPerSquareMeter::new(500.0), longwave: WattsPerSquareMeter::new(330.0) };
            freezing.step(&now[0], &Sky::default(), Seconds::new(60.0), w);
            drying.step(&now[1], &day, Seconds::new(60.0), w);
            for _ in 0..240 {
                w.step();
            }
        };
        let far = |w: &World| {
            let moved = |k: usize, b| (w.pose(b).unwrap().position - from[k]).length();
            [moved(0, slides), moved(1, holds)]
        };
        for _ in 0..20 {
            minute([sample(3.0, PrecipKind::Rain, 5.0); 2], &mut w);
        }
        assert!(w.film(cold).unwrap().wet > 0.99 && w.film(cold).unwrap().iced == 0.0);
        assert!(far(&w).iter().all(|d| *d < 1e-3), "{:?}", far(&w));
        for _ in 0..60 {
            let dry = Sample { humidity: 0.4, ..sample(20.0, PrecipKind::None, 0.0) };
            minute([sample(-4.0, PrecipKind::None, 0.0), dry], &mut w);
        }
        let (iced, dried) = (w.film(cold).unwrap(), w.film(warm).unwrap());
        assert!(iced.iced > 0.5, "{iced:?}");
        let [slid, held] = far(&w);
        assert!(slid > 2.0 && held < 1e-3, "{slid} and {held}, {dried:?}");
        assert!(dried == Film::DRY, "{dried:?}");
        w.remove_body(cold);
        freezing.step(&sample(0.0, PrecipKind::None, 0.0), &Sky::default(), Seconds::new(1.0), &mut w);
        assert!(freezing.list.is_empty());
    }
}
