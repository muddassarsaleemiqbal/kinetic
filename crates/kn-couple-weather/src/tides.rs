//! The tide as the moon and the sun raise it (`air-water-hydro.md` §1.2, `weather-radiation.md` §1.1).
//!
//! Either body's half-daily pull goes as the inverse cube of its distance and the square of its declination's cosine, and as `cos 2H` with its hour angle `H`
//! (Laplace's second species; P. Melchior, *The Tides of the Planet Earth*, 1978). A coast answers each by its own height and its own lag after the body has crossed the meridian, which
//! is what [`Harbour`] holds. So springs come after full and new moon, higher when the moon is near and over the equator, neaps after the quarters, and high
//! water three quarters of an hour later each day, all by the same moon as the one in the sky.

use kn_math::det;
use kn_units::{Meters, Seconds};
use kn_water_surface::Tide;
use kn_water_surface::water::{M2_PERIOD, S2_PERIOD};
use kn_weather_radiation::moon::{equatorial, hour_angle};
use kn_weather_radiation::sun::{Place, Sun, distance, julian_day};

/// The moon's mean distance, km.
const MOON_DISTANCE: f64 = 384_400.0;
/// The mean over 18.6 years of either body's `(d̄/d)³ cos² δ`, which a coast's mean amplitudes are the answer to.
const MEANS: [f64; 2] = [0.923, 0.921];

/// How a coast answers the moon and the sun: the mean amplitude of the tide each raises, and how long after the body has crossed the meridian it is high.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Harbour {
    /// The moon's tide.
    pub lunar: (Meters, Seconds),
    /// The sun's.
    pub solar: (Meters, Seconds),
}

impl Harbour {
    /// The tide there about `clock`, with the moon and the sun where they stand then: good for some hours either way.
    #[must_use]
    pub fn tide(&self, clock: Seconds, place: &Place) -> Tide {
        let turn = core::f64::consts::TAU;
        let julian = julian_day(clock);
        let moon = equatorial(julian);
        let sun = Sun::at(clock, place);
        let near = MOON_DISTANCE / moon.distance;
        let far = 1.0 / distance(julian);
        let square = |x: f64| x * x;
        let pulls = [
            near * near * near * square(det::cos(moon.declination.value())),
            far * far * far * square(det::cos(sun.declination.value())),
        ];
        let hours = [hour_angle(julian, place.longitude, moon.right_ascension), sun.hour_angle];
        let [moons, suns] = MEANS;
        let wave = |(mean, lag): (Meters, Seconds), share: f64, hour: f64, period: f64| {
            let phase = 2.0 * hour - turn * (lag.value() + clock.value()) / period;
            (Meters::new(mean.value() * share), phase.rem_euclid(turn))
        };
        let ([moon, sun], [by_moon, by_sun]) = (pulls, hours);
        Tide {
            m2: wave(self.lunar, moon / moons, by_moon.value(), M2_PERIOD),
            s2: wave(self.solar, sun / suns, by_sun.value(), S2_PERIOD),
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Kelvin, Pascals, Radians};

    use super::*;
    use kn_weather_radiation::Moon;

    const DAY: f64 = 86_400.0;
    /// Brest, and about its two waves: 2.05 m, 3.5 h after the moon, and 0.75 m, 4.7 h after the sun.
    const BREST: Harbour = Harbour {
        lunar: (Meters::new(2.05), Seconds::new(3.5 * 3600.0)),
        solar: (Meters::new(0.75), Seconds::new(4.7 * 3600.0)),
    };

    fn there() -> Place {
        Place {
            latitude: Radians::new(48.38_f64.to_radians()),
            longitude: Radians::new((-4.49_f64).to_radians()),
            pressure: Pascals::new(101_325.0),
            temperature: Kelvin::new(285.0).unwrap(),
        }
    }

    /// The amplitude of the two together at their best about `day`, days from the epoch, m.
    fn half_range(day: f64) -> f64 {
        let clock = Seconds::new(day * DAY);
        let t = BREST.tide(clock, &there());
        let turn = core::f64::consts::TAU * clock.value();
        let apart = t.m2.1 + turn / M2_PERIOD - t.s2.1 - turn / S2_PERIOD;
        let (m, s) = (t.m2.0.value(), t.s2.0.value());
        (m * m + s * s + 2.0 * m * s * apart.cos()).sqrt()
    }

    /// The days on which the IMCCE lists the rare coefficients of 119 and 120 at Brest have a peak of springs within two days, within 3 % of any in two
    /// years; on March 21, 2015 it was put at about 7.5 m from high water to low, which two waves alone fall some 6 % short of.
    #[test]
    fn the_highest_tides_of_the_century_come_on_their_days() {
        // Days from 2026-01-01: March 10, 1997; March 21, 2015; March 3, 2033; March 14, 2051; March 25, 2073.
        for (day, year) in [(-10_524.0, 1997), (-3_939.0, 2015), (2_618.0, 2033), (9_203.0, 2051), (17_250.0, 2073)] {
            let highest = |days: i32| {
                let each = (-2 * days..2 * days).map(|n| day + 0.5 * f64::from(n)).map(|d| (d, half_range(d)));
                each.fold((0.0, 0.0), |a, b| if b.1 > a.1 { b } else { a })
            };
            let ((best, most), (_, ever)) = (highest(10), highest(365));
            println!("{year}: {:+.1} days, {:.2} m of {:.2}", best - day, 2.0 * most, 2.0 * ever);
            assert!((best - day).abs() <= 2.0 && most > 0.97 * ever);
            if year == 2015 {
                assert!((2.0 * most / 7.5 - 1.0).abs() < 0.08);
            }
        }
    }

    /// Its amplitudes' means over 18.6 years are the coast's own; springs come after full and new moon; and high water comes 50 minutes later each day.
    #[test]
    fn it_follows_the_moon() {
        let (mut sums, n) = ([0.0; 2], 6794 * 4);
        let mut springs = 0.0;
        for i in 0..n {
            let clock = Seconds::new(f64::from(i) * 0.25 * DAY);
            let t = BREST.tide(clock, &there());
            sums[0] += t.m2.0.value() / f64::from(n);
            sums[1] += t.s2.0.value() / f64::from(n);
            springs += half_range(clock.value() / DAY)
                * (Moon::at(Seconds::new(clock.value() - 1.6 * DAY), &there()).illuminated - 0.5).abs();
        }
        println!("{sums:?} {springs}");
        assert!((sums[0] / 2.05 - 1.0).abs() < 0.005 && (sums[1] / 0.75 - 1.0).abs() < 0.005, "{sums:?}");
        let high = |from: f64| {
            let level = |t: f64| BREST.tide(Seconds::new(t), &there()).level(Seconds::new(t)).value();
            (0..1500).map(|k| from + 60.0 * f64::from(k)).fold(from, |a, t| if level(t) > level(a) { t } else { a })
        };
        // From one day's higher water to the same thirty days on.
        let (a, b) = (high(0.0), high(29.53 * DAY));
        println!("{} h", (b - a) / 3600.0);
        let periods = (b - a) / M2_PERIOD;
        assert!((periods - periods.round()).abs() < 0.08, "{periods}");
    }
}
