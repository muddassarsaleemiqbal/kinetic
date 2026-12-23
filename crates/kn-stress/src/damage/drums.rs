//! One of the workshop bay's stands (`damage-wear.md` §8.2, bench 4): three kinds of brake of one friction, hold the same car down the same hill.
//!
//! A disc, a drum with a leading and a trailing shoe and a duo-servo drum ([`kn_couple_traction::Shoes`]), each at 191 N·m on a wheel of 0.31 m: 7.4 kW at 12 m/s,
//! the dyno's own. Cold the drums need no more pressure in the line than the disc, or a third of it. Hot, their linings fade alike, and the more a brake helped itself the more
//! it then lacks; and the hot drums have grown away from their shoes, so the pedal goes down.

use kn_couple_traction::{Shoes, Stands};
use kn_units::{Joules, Kelvin, Meters, Newtons, Seconds, SquareMeters};
use kn_wear::Pad;

/// The air, K, the power each holds, W, and its wheel's speed, rad/s.
const AIR: f64 = 293.15;
const POWER: f64 = 2500.0 * 9.81 * 0.1 * 12.0 / 4.0;
pub(super) const TURNS: f64 = 12.0 / 0.31;
/// The iron's heat, J/K, and cooling, W/K, a disc's and a drum's alike.
const IRON: (f64, f64) = (3_680.0, 15.0);
/// The disc's piston's area, m², and how far out its pads sit, m.
const DISC: (f64, f64) = (1.018e-3, 0.10);
/// The drums' width across, m, and their wheel cylinders' pistons' area, m² (19 mm).
const DRUM: f64 = 0.230;
const CYLINDER: f64 = 2.835e-4;

/// What the stand shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Compared {
    /// The iron's temperature, °C.
    pub hot: f64,
    /// The linings' friction.
    pub friction: f64,
    /// How wet they are, 0 to 1.
    pub wet: f64,
    /// The pressure that holds the car, Pa: the disc's, the leading and trailing drum's, the duo-servo's.
    pub lines: [f64; 3],
    /// How much farther each of the drums' pistons goes than when they were set, m.
    pub longer: f64,
}

/// The three brakes.
pub(super) struct Drums {
    lining: Pad,
    iron: f64,
}

impl Drums {
    pub(super) fn new() -> Self {
        Self { lining: Pad::organic(SquareMeters::new(0.012), Meters::new(0.006)), iron: AIR }
    }

    fn hot(&self) -> Kelvin {
        Kelvin::new(self.iron).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Holds the car for `dt` s.
    pub(super) fn step(&mut self, dt: f64) {
        self.lining.absorb(Joules::new(POWER * dt), self.hot());
        let (holds, cools) = IRON;
        self.iron += (POWER - cools * (self.iron - AIR)) * dt / holds;
    }

    /// Stands them two minutes in water.
    pub(super) fn dunk(&mut self) {
        self.lining.soak(Seconds::new(120.0));
        self.iron = AIR;
    }

    /// New linings on cold iron.
    pub(super) fn renew(&mut self) {
        self.lining.renew();
        self.iron = AIR;
    }

    pub(super) fn reading(&self) -> Compared {
        let mu = self.lining.friction_at(self.hot());
        let torque = POWER / TURNS;
        let (piston, out) = DISC;
        let [apart, linked] = [Stands::Apart, Stands::Linked].map(|s| Shoes::car(Meters::new(DRUM), s));
        let drum = |shoes: Shoes| torque / (shoes.torque(Newtons::new(1.0), mu, false).value() * CYLINDER);
        Compared {
            hot: self.iron - 273.15,
            friction: mu,
            wet: self.lining.wetness(),
            lines: [torque / (2.0 * mu * out * piston), drum(apart), drum(linked)],
            longer: apart.grows(self.iron - AIR).value(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Drums;

    /// Cold they need 23, 25 and 9 bar. Hot, at 500 °C and a friction of 0.30, the disc needs a third more, the leading and trailing drum half as much again and
    /// the duo-servo twice, and their pistons go 1.4 mm farther. Wet through, at half their friction, the duo-servo needs four times what it did.
    #[test]
    fn a_drum_that_helps_itself_fades_the_most() {
        let mut stand = Drums::new();
        let cold = stand.reading();
        (0..6000).for_each(|_| stand.step(1.0 / 6.0));
        let hot = stand.reading();
        println!("{cold:?}\n{hot:?}");
        for ((a, b), (bar, more)) in cold.lines.iter().zip(hot.lines).zip([(23.4, 1.33), (24.8, 1.52), (8.8, 2.03)]) {
            assert!((a / 1e5 - bar).abs() < 0.3 && (b / a - more).abs() < 0.03, "{cold:?} {hot:?}");
        }
        assert!((hot.longer * 1e3 - 1.16).abs() < 0.1, "{}", hot.longer);
        stand.renew();
        stand.dunk();
        let wet = stand.reading();
        assert!((3.9..5.0).contains(&(wet.lines[2] / cold.lines[2])), "{wet:?}");
    }
}
