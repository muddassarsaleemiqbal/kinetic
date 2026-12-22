//! The wind's gusts from the weather into the air (`air-water-atmosphere.md` §3.2 and §4): everything in a region's wind that is
//! not the weather's steady 10 m wind.
//!
//! - **Turbulence**: `kn-atmo`'s frozen von Kármán field, carried along by the wind as it blows and veers, its strength from the
//!   wind near the ground (MIL-F-8785C) and aloft from how gusty the weather is, 6 m/s at a storm's worst. So two cranes a
//!   road apart do not sway together, and a boom's tip meets a gust before its foot.
//! - **Downbursts** out of the thunderstorms ([`kn_weather::Burst`]), each spreading over the ground as it falls. A row of
//!   them along a cold front is a squall.

use kn_atmo::Air;
use kn_atmo::turbulence::{Drifting, FrozenField};
use kn_atmo::wind::Downburst;
use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond, Seconds};
use kn_weather::{Burst, WeatherWorld};

/// The turbulence's integral scale, m: MIL-F-8785C's along the wind 20 m up, 20 / (0.177 + 0.0027 × 20)^1.2, the height of a
/// crane's middle and of a mast's anemometer twice over.
const SCALE: Meters = Meters::new(116.0);
/// The strongest turbulence aloft, m/s, where the weather is as gusty as it gets (`air-water-atmosphere.md` §4.1's severe).
const SEVERE: f64 = 6.0;
/// The field repeats over this far across, m, so what carries it is kept within one repeat.
const REPEATS: f64 = 1_280.0;

/// What of a [`Gusts`] changes in play, to save: how far the wind has carried the turbulence, the time it has done so to and
/// how gusty the weather was.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GustsSaved {
    carried: DVec3,
    at: Option<Seconds>,
    aloft: MetersPerSecond,
}

/// The gusts over one region.
#[derive(Clone, Debug)]
pub struct Gusts {
    /// The region's x and z of the weather map's south-west corner.
    corner: (Meters, Meters),
    field: FrozenField,
    now: GustsSaved,
    bursts: Vec<Downburst>,
}

impl Gusts {
    /// The gusts of `seed` over a region whose x and z of the weather map's south-west corner are `x` and `z`.
    #[must_use]
    pub fn new(seed: u64, x: Meters, z: Meters) -> Self {
        let field = FrozenField::new(seed, SCALE);
        Self { corner: (x, z), field, now: GustsSaved::default(), bursts: Vec::new() }
    }

    /// Carries the gusts to `now` under `weather`, the region's wind the one at (`east`, `north`) on the map.
    pub fn step(&mut self, weather: &WeatherWorld, now: Seconds, (east, north): (Meters, Meters)) {
        let before = self.now.at.replace(now).unwrap_or(now);
        if let Some(sample) = weather.weather(east, north) {
            let dt = (now.value() - before.value()).max(0.0);
            let wind = DVec3::new(sample.wind.east.value(), 0.0, -sample.wind.north.value());
            let far = self.now.carried + wind * dt;
            self.now.carried = DVec3::new(far.x.rem_euclid(REPEATS), 0.0, far.z.rem_euclid(REPEATS));
            self.now.aloft = MetersPerSecond::new(SEVERE * sample.gust.clamp(0.0, 1.0));
        }
        let corner = self.corner;
        self.bursts.clear();
        self.bursts.extend(weather.bursts().iter().filter(|burst| burst.blows(now)).map(|burst| placed(burst, corner)));
    }

    /// Lays the gusts into `air`.
    pub fn apply<'a>(&'a self, air: &mut Air<'a>) {
        air.high_sigma = self.now.aloft;
        air.field = Some(Drifting { field: &self.field, by: self.now.carried });
        air.bursts = &self.bursts;
    }

    /// The bursts blowing over the region, in its own axes.
    #[must_use]
    pub fn bursts(&self) -> &[Downburst] {
        &self.bursts
    }

    /// What changes in play, to save.
    #[must_use]
    pub const fn saved(&self) -> GustsSaved {
        self.now
    }

    /// Reads [`Gusts::saved`] back; the bursts are the weather's own to save, and come with its next step.
    pub const fn restore(&mut self, saved: GustsSaved) {
        self.now = saved;
    }
}

/// `burst` in a region's own axes, x east and z south, the weather map's south-west corner at `corner` in them.
fn placed(burst: &Burst, corner: (Meters, Meters)) -> Downburst {
    let (x, z) = (corner.0 + burst.east, corner.1 - burst.north);
    Downburst {
        middle: DVec3::new(x.value(), 0.0, z.value()),
        born: burst.born,
        peak: burst.peak,
        moves: DVec3::new(burst.moves.0.value(), 0.0, -burst.moves.1.value()),
    }
}

#[cfg(test)]
mod tests;
