//! A schedule: out along a route, a dwell, back, and a dwell at home, repeating.

use kn_math::det;

/// A citizen's day along a route of length `L`: out from the start at `speed` (taking `T = L / v`), a dwell of
/// `away` at the far end, back, and home until the period ends; shifted by `offset` so a population is spread through
/// its day. A short period with short dwells is a patrol.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Schedule {
    /// The walking speed, m/s.
    pub speed: f64,
    /// The dwell at the far end, s.
    pub away: f64,
    /// The whole cycle, s (a day, or a patrol's round); at least out, away and back.
    pub period: f64,
    /// Where in the cycle time zero falls, s.
    pub offset: f64,
}

/// Where the schedule puts a citizen at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moment {
    /// The arc length along the route, m.
    pub s: f64,
    /// Its rate, m/s: the speed out, minus it back, zero dwelling.
    pub rate: f64,
}

impl Schedule {
    /// The time one way takes on a route of `length`.
    #[must_use]
    pub fn one_way(&self, length: f64) -> f64 {
        length / self.speed.max(1e-6)
    }

    /// The cycle's length, never shorter than out, away and back.
    fn cycle(&self, length: f64) -> f64 {
        self.period.max(2.0 * self.one_way(length) + self.away.max(0.0))
    }

    /// The time `t` within its cycle, and the count of whole cycles before it.
    fn split(&self, t: f64, length: f64) -> (f64, f64) {
        let p = self.cycle(length);
        let u = t + self.offset;
        let whole = (u / p).floor();
        (det::clamp(u - whole * p, 0.0, p), whole)
    }

    /// The arc length and its rate at time `t` on a route of `length`.
    #[must_use]
    pub fn at(&self, t: f64, length: f64) -> Moment {
        let one = self.one_way(length);
        let away = self.away.max(0.0);
        let (x, _) = self.split(t, length);
        let v = self.speed.max(1e-6);
        if x < one {
            Moment { s: v * x, rate: v }
        } else if x < one + away {
            Moment { s: length, rate: 0.0 }
        } else if x < 2.0 * one + away {
            Moment { s: length - v * (x - one - away), rate: -v }
        } else {
            Moment { s: 0.0, rate: 0.0 }
        }
    }

    /// The time spent walking from the cycle's start to `x` within it.
    fn walked_within(&self, x: f64, length: f64) -> f64 {
        let one = self.one_way(length);
        let away = self.away.max(0.0);
        det::min(x, one) + det::clamp(x - one - away, 0.0, one)
    }

    /// The time spent walking between `a` and `b` (`b ≥ a`), in closed form: whole cycles count both legs.
    #[must_use]
    pub fn walking_between(&self, a: f64, b: f64, length: f64) -> f64 {
        let walked = |t: f64| {
            let (x, whole) = self.split(t, length);
            whole * 2.0 * self.one_way(length) + self.walked_within(x, length)
        };
        (walked(b) - walked(a)).max(0.0)
    }
}
