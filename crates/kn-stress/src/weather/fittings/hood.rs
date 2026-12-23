//! The parked pickup's bonnet on its two gas struts: someone lifts it when asked to, and it stays up or does not.

use kn_couple_weather::Bonnet;
use kn_couple_weather::bonnet::{Air, Lies};
use kn_math::det;
use kn_units::{Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond, Newtons, Radians, Seconds};
use kn_weather_synoptic::{PrecipKind, Sample};

/// Its step, s, and the longest it is stepped for at the end of a stretch: by then it lies somewhere.
const FINE: f64 = 1.0 / 240.0;
const SETTLES: f64 = 20.0;
/// How gusts come and go about the mean wind: their size over it at the gustiest, and how often, rad/s. The 1 m wind's share of the 10 m wind (an estimate for a yard).
const GUSTS: (f64, [f64; 2]) = (0.5, [0.9, 2.3]);
const LOW: f64 = 0.6;
/// The years a press adds to its struts, and the age at which they are renewed, and how warm those years were, °C.
const YEARS: f64 = 5.0;
const RENEWED: f64 = 14.0;
const MILD: f64 = 12.0;
const YEAR: f64 = 31_557_600.0;

/// What the bonnet reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hood {
    /// How far up it is, and what it does.
    pub angle: Radians,
    /// See [`Hood::angle`].
    pub lies: Lies,
    /// The age of its struts, years, the share of their gas they have, and what each pushes with all the way out in this warmth.
    pub struts: (f64, f64, Newtons),
    /// The snow lying on it.
    pub snow: KilogramsPerSquareMeter,
    /// How fast its edge last met its latch.
    pub slammed: MetersPerSecond,
}

/// The bonnet and the air about it.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Lid {
    bonnet: Bonnet,
    years: f64,
    warm: Kelvin,
    /// The mean wind onto its front, how gusty it is, and how long it has blown.
    wind: MetersPerSecond,
    gust: f64,
    time: f64,
}

impl Lid {
    pub(super) const fn new(air: Kelvin) -> Self {
        let wind = MetersPerSecond::new(0.0);
        Self { bonnet: Bonnet::pickup(), years: 0.0, warm: air, wind, gust: 0.0, time: 0.0 }
    }

    /// Someone lifts it, or pulls it shut.
    pub(super) const fn try_it(&mut self) {
        self.bonnet.try_it();
    }

    /// Its struts are some years older, or, old enough, new again.
    pub(super) fn age(&mut self) {
        if self.years > RENEWED {
            self.years = 0.0;
            self.bonnet.strut = Bonnet::pickup().strut;
        } else {
            self.years += YEARS;
            self.bonnet.strut.ages(Seconds::new(YEARS * YEAR), Kelvin::from_celsius(MILD).unwrap_or(self.warm));
        }
    }

    /// `dt` in `weather` with `lies` of snow on the ground beside it. The pickup faces south. Where it is `live`, it is left to [`Lid::turn`].
    pub(super) fn stand(&mut self, weather: &Sample, lies: KilogramsPerSquareMeter, (dt, live): (Seconds, bool)) {
        (self.warm, self.gust) = (weather.temperature, weather.gust);
        self.wind = MetersPerSecond::new(LOW * weather.wind.north.value());
        self.bonnet.strut.ages(dt, self.warm);
        self.years += dt.value() / YEAR;
        let snows = matches!(weather.kind, PrecipKind::WetSnow | PrecipKind::DrySnow);
        if self.bonnet.lies() == Lies::Shut {
            let falls = if snows { weather.rate.value() * dt.value() } else { 0.0 };
            // What has melted off the ground has melted off it.
            let on = (self.bonnet.snow.value() + falls).min(lies.value());
            self.bonnet.snow = KilogramsPerSquareMeter::new(on);
        }
        if !live {
            self.turn(Seconds::new(dt.value().min(SETTLES)));
        }
    }

    /// It moves for `dt`.
    pub(super) fn turn(&mut self, dt: Seconds) {
        let mut left = dt.value();
        while left > 1e-9 {
            let step = left.min(FINE);
            left -= step;
            self.time += step;
            let (size, [slow, quick]) = GUSTS;
            let puffs = 0.6 * det::sin(slow * self.time) + 0.4 * det::sin(quick * self.time);
            let wind = MetersPerSecond::new(self.wind.value() * (1.0 + size * self.gust * puffs));
            self.bonnet.step(Air { warm: self.warm, wind }, Seconds::new(step));
        }
    }

    pub(super) fn reads(&self) -> Hood {
        let strut = &self.bonnet.strut;
        Hood {
            angle: self.bonnet.angle(),
            lies: self.bonnet.lies(),
            struts: (self.years, strut.left, strut.gas(Meters::new(0.0), self.warm).0),
            snow: self.bonnet.snow,
            slammed: self.bonnet.slammed(),
        }
    }
}
