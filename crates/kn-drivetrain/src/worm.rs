//! A worm and its wheel (`docs/catalogue/drivetrain.md`, `gear_open`): one screw thread on a wheel's rim, a great ratio in one step, and nearly all of it sliding.
//!
//! With the thread's lead angle `λ`, its flank's angle `φ` and the friction `μ`, a worm that drives gives `(cos φ − μ tan λ) / (cos φ + μ cot λ)` of its work, and a wheel that drives the worm back `(cos φ − μ cot λ) / (cos φ + μ tan λ)` (Shigley, *Mechanical
//! Engineering Design*, ch. 13-17). Where the second is nothing or less it **holds**: no load on the wheel turns the worm, however great. That hangs on the friction, and that falls as it slides faster (AGMA 6034), so a worm that holds at rest may run away once it is
//! shaken loose or driven down.

use kn_units::{MetersPerSecond, NewtonMeters, Radians};

/// Feet a minute in a metre a second.
const FEET: f64 = 196.85;

/// A worm on a bronze wheel.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Worm {
    /// The wheel's teeth over the worm's threads.
    pub ratio: f64,
    /// Its thread's lead angle and its flank's.
    pub lead: Radians,
    /// See `lead`.
    pub flank: Radians,
    /// Its thread's mean radius, m.
    pub radius: f64,
}

impl Worm {
    /// How fast its flanks slide with the worm at `turns` rad/s.
    #[must_use]
    pub fn slides(&self, turns: f64) -> MetersPerSecond {
        MetersPerSecond::new(turns.abs() * self.radius / libm::cos(self.lead.value()))
    }

    /// Hard steel's friction on bronze in its oil as they slide (AGMA 6034-B92): 0.15 at rest, 0.02 at 10 m/s.
    #[must_use]
    pub fn friction(slides: MetersPerSecond) -> f64 {
        let v = slides.value() * FEET;
        if v <= 0.0 {
            0.15
        } else if v <= 10.0 {
            0.124 * libm::exp(-0.074 * libm::pow(v, 0.645))
        } else {
            0.103 * libm::exp(-0.110 * libm::pow(v, 0.450)) + 0.012
        }
    }

    /// The share of the worm's work that the wheel gives, and the share of the wheel's that the worm gives, driven back: nothing or less where it holds.
    #[must_use]
    pub fn efficiency(&self, friction: f64) -> [f64; 2] {
        let (tan, cos) = (libm::tan(self.lead.value()), libm::cos(self.flank.value()));
        let pays = |along: f64| (cos - friction * along) / (cos + friction / along);
        [pays(tan), pays(1.0 / tan)]
    }

    /// The least and the most torque on the worm that leave it standing, or going on as it goes, with `load` on its wheel: under the first the load goes down, over the second it comes up. The first is under zero where it holds, so that it has to be driven down.
    #[must_use]
    pub fn stands(&self, load: NewtonMeters, friction: f64) -> [NewtonMeters; 2] {
        let [up, back] = self.efficiency(friction);
        let even = load.value().abs() / self.ratio;
        let (down, up) = (even * back, even / up);
        // A load the other way is the same worm in a mirror.
        let [low, high] = if load.value() < 0.0 { [-up, -down] } else { [down, up] };
        [NewtonMeters::new(low), NewtonMeters::new(high)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn of(degrees: f64, flank: f64) -> Worm {
        let lead = Radians::new(degrees.to_radians());
        Worm { ratio: 60.0, lead, flank: Radians::new(flank.to_radians()), radius: 0.012 }
    }

    /// Shigley's table 13-6: with a friction of 0.05, 25.2 % at a lead of 1°, 45.7 at 2.5, 62.6 at 5 and 76.6 at 10.
    #[test]
    fn it_gives_what_the_handbook_has() {
        for (lead, share) in [(1.0, 0.252), (2.5, 0.457), (5.0, 0.626), (10.0, 0.766)] {
            let [up, _] = of(lead, 14.5).efficiency(0.05);
            assert!((up - share).abs() < 0.001, "{up} at {lead}");
        }
    }

    /// At rest a 4° worm holds any load and has to be driven down; sliding at 3 m/s it no longer does. One of 20° never holds.
    #[test]
    fn a_shallow_one_holds_until_it_slides() {
        let (still, fast) = (Worm::friction(MetersPerSecond::ZERO), Worm::friction(MetersPerSecond::new(3.0)));
        assert!((still - 0.15).abs() < 1e-12 && (0.02..0.035).contains(&fast), "{fast}");
        let load = NewtonMeters::new(60.0);
        let (shallow, steep) = (of(4.0, 20.0), of(20.0, 20.0));
        let [down, up] = shallow.stands(load, still).map(NewtonMeters::value);
        println!("{down:.2} to {up:.2} N m for 1");
        assert!(down < 0.0 && up > 2.0);
        assert!(shallow.stands(load, fast)[0].value() > 0.0 && steep.stands(load, still)[0].value() > 0.0);
        let [low, high] = shallow.stands(-load, still).map(NewtonMeters::value);
        assert!((low + up).abs() < 1e-12 && (high + down).abs() < 1e-12);
    }
}
