//! The weather on the decks things stand on: truck beds, trailers, steel plates, a crane's walkways. Each keeps the film a
//! road cell does ([`Cover`]: rain wets it, it drains and dries, and black ice forms on it as the air freezes), and the
//! water and ice standing on it reach the world as the body's [`Film`], so a load slides on an iced bed.
//!
//! A deck's water or ice counts whole at half its texture's depth, where its peaks no longer stand through it: the depth
//! `kn-tyre` reads ice on a road by. What a load covers is taken to be as wet as the rest: water creeps under it.

use kn_physics::{BodyId, Film, World};
use kn_units::Seconds;
use kn_weather::ground::{Cover, Sky};
use kn_weather_surface::Road;
use kn_weather_synoptic::Sample;

/// How far a share of a film changes before the world is told, so that a load standing in the rain is not woken by every
/// drop.
const TOLD: f64 = 0.02;
/// Water's and ice's densities, kg/m³.
const WATER: f64 = 1000.0;
const ICE: f64 = 917.0;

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
        let half = 0.5 * kn_math::det::max(self.surface.texture.value(), 1e-5);
        let film = &self.cover.film;
        [film.water.value() / WATER, film.ice.value() / ICE].map(|depth| smooth(depth / half))
    }
}

impl Decks {
    /// `dt` of `weather` under `sky` on every deck, told to `world`, whose bodies keep what grease they have. A deck whose
    /// body is gone is dropped.
    pub fn step(&mut self, weather: &Sample, sky: &Sky, dt: Seconds, world: &mut World) {
        self.list.retain_mut(|d| {
            let Some(was) = world.film(d.body) else { return false };
            d.cover.step(weather, sky, &d.surface, dt);
            let [wet, iced] = d.shares();
            let far = |a: f64, b: f64| (a - b).abs() > TOLD || (a != b && (b == 0.0 || b == 1.0));
            if far(was.wet, wet) || far(was.iced, iced) {
                world.set_film(d.body, Film { wet, iced, ..was });
            }
            true
        });
    }
}

#[cfg(test)]
mod tests {
    use kn_math::{DQuat, DVec3};
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape};
    use kn_units::{Meters, WattsPerSquareMeter};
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
