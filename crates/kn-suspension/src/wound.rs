//! A coil spring that is wound up, as a door's counterbalance is: its wire bends where a pressed coil's twists.
//!
//! Its rate is a straight bar's of its wire's whole length, `E d⁴ / (64 D N)` a radian, and the stress at its wire's inside `K_i 32 M / (π d³)` (Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, section 10-12). How many
//! turns that takes follows the same book's table 10-10 for oil-tempered wire that was never peened: from nothing to 0.53 of its tensile strength it lasts 10⁵, by Goodman's line an even bending of 0.36; a thousand at nine tenths of
//! its strength, and a straight line on logarithms between and past them.

use core::f64::consts::PI;

use kn_units::{Meters, NewtonMeters, NewtonMetersPerRadian, Pascals};

use crate::spring::YOUNG;

/// What an even bending takes a wire of its strength in a thousand turns and in a hundred thousand.
const EVEN: [f64; 2] = [0.9, 0.265 / (1.0 - 0.265)];
/// Each of those.
const TURNS: [f64; 2] = [1e3, 1e5];

/// A wound spring.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wound {
    /// Its wire's diameter.
    pub wire: Meters,
    /// Its coils' mean diameter.
    pub coil: Meters,
    /// Its coils.
    pub coils: f64,
}

impl Wound {
    /// Its rate.
    #[must_use]
    pub fn rate(&self) -> NewtonMetersPerRadian {
        let d = self.wire.value();
        NewtonMetersPerRadian::new(YOUNG * d * d * d * d / (64.0 * self.coil.value() * self.coils))
    }

    /// The stress at its wire's inside under a torque.
    #[must_use]
    pub fn stress(&self, torque: NewtonMeters) -> Pascals {
        let d = self.wire.value();
        let c = self.coil.value() / d;
        let inside = (4.0 * c * c - c - 1.0) / (4.0 * c * (c - 1.0));
        Pascals::new(inside * 32.0 * torque.value().abs() / (PI * d * d * d))
    }

    /// Oil-tempered wire's tensile strength, Pa: `1 855 MPa / d^0.187`, `d` in mm (Shigley, table 10-4).
    #[must_use]
    pub fn strength(&self) -> Pascals {
        Pascals::new(1.855e9 / libm::pow(1e3 * self.wire.value(), 0.187))
    }

    /// How often it can be wound from `low` to `high` before it breaks.
    #[must_use]
    pub fn lasts(&self, low: NewtonMeters, high: NewtonMeters) -> f64 {
        let (low, high) = (self.stress(low).value(), self.stress(high).value());
        let most = self.strength().value();
        let even = 0.5 * (high - low).abs() / (most - 0.5 * (high + low)).max(1e-3 * most);
        let [many, few] = [EVEN[1], EVEN[0]];
        let slope = libm::log(TURNS[1] / TURNS[0]) / libm::log(few / many);
        TURNS[0] * libm::pow(few / even.max(1e-9), slope)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A door's: 175 coils of 11.5 mm wire, 80 mm across: 4.0 N·m a radian by its formula; at 120 N·m its inside bears `1.119 · 804` = 900 MPa, 0.77 of what its wire breaks at; and table 10-10's own line, 10⁵ turns from
    /// nothing to 0.53 of that.
    #[test]
    fn it_winds_and_lasts_as_the_book_has_it() {
        let door = Wound { wire: Meters::new(0.0115), coil: Meters::new(0.080), coils: 175.0 };
        assert!((door.rate().value() / (206e9 * 1.749e-8 / (64.0 * 0.080 * 175.0)) - 1.0).abs() < 1e-3);
        let stress = door.stress(NewtonMeters::new(120.0)).value();
        println!("{:.0} MPa of {:.0}", 1e-6 * stress, 1e-6 * door.strength().value());
        assert!((stress / 899.0e6 - 1.0).abs() < 0.01);
        let torque = NewtonMeters::new(0.53 * door.strength().value() / door.stress(NewtonMeters::new(1.0)).value());
        assert!((door.lasts(NewtonMeters::ZERO, torque) / 1e5 - 1.0).abs() < 1e-9);
    }
}
