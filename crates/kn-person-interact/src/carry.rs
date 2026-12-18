//! Carrying with real weight (`person-motion-interaction.md` §3.3; Waters et al., "Revised NIOSH equation for the
//! design and evaluation of manual lifting tasks", *Ergonomics* 36(7), 1993; ISO 11228-1).
//!
//! A carried item stays a body of its own in the world, held to the hands by bounded rows, so its weight reaches the
//! feet through the arms: the person's foot load rises by exactly `m g`. What the person may do with it goes by its
//! mass: up to 12 kg in one hand, the other free; to 25 kg in both, no running and no ladders; to 50 kg braced, slowly;
//! over 50 kg refused for one person.

use kn_math::det;
use kn_units::{Kilograms, MetersPerSecond, Newtons};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;

/// How an item is carried.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Carry {
    /// In one hand, the other free (up to 12 kg).
    OneHand,
    /// In both hands, close to the waist (12 to 25 kg): walk at most [`TWO_HAND_SPEED`], no ladders.
    TwoHand,
    /// Braced in both hands, leaning back (25 to 50 kg): walk at most [`BRACED_SPEED`], no ladders.
    Braced,
    /// Too heavy to lift alone (over 50 kg): push, roll or slide it, or lift it with a jack, a winch or a hoist.
    Refused {
        /// Its mass, for the hint.
        mass: Kilograms,
    },
}

/// The heaviest one-hand carry, kg (§3.3).
pub const ONE_HAND: f64 = 12.0;
/// The heaviest two-hand carry, kg (§3.3).
pub const TWO_HAND: f64 = 25.0;
/// The heaviest braced carry, kg (§3.3).
pub const BRACED: f64 = 50.0;
/// The fastest two-hand carry: the middle of §3.3's 1.3–1.6 m/s.
pub const TWO_HAND_SPEED: MetersPerSecond = MetersPerSecond::new(1.45);
/// The fastest braced carry: the middle of §3.3's 0.6–1.1 m/s.
pub const BRACED_SPEED: MetersPerSecond = MetersPerSecond::new(0.85);

impl Carry {
    /// How an item of `mass` is carried.
    #[must_use]
    pub fn of(mass: Kilograms) -> Self {
        let m = mass.value();
        if m <= ONE_HAND {
            Self::OneHand
        } else if m <= TWO_HAND {
            Self::TwoHand
        } else if m <= BRACED {
            Self::Braced
        } else {
            Self::Refused { mass }
        }
    }

    /// The walking speed this carry allows, of a commanded `speed`.
    #[must_use]
    pub fn speed(&self, speed: MetersPerSecond) -> MetersPerSecond {
        let cap = match self {
            Self::OneHand => return speed,
            Self::TwoHand => TWO_HAND_SPEED.value(),
            Self::Braced => BRACED_SPEED.value(),
            Self::Refused { .. } => 0.0,
        };
        MetersPerSecond::new(det::min(speed.value(), cap))
    }

    /// Whether a ladder may be climbed carrying it: only with a hand free.
    #[must_use]
    pub fn climbs(&self) -> bool {
        matches!(self, Self::OneHand)
    }
}

/// How much the feet's load rises carrying `mass`: its weight, `m g`.
#[must_use]
pub fn foot_load(mass: Kilograms) -> Newtons {
    Newtons::new(mass.value() * G)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// PER-13 (a): a 25 kg crate is a two-hand carry raising the foot load by 245.2 N; a 60 kg engine block is
    /// refused; a 35 kg battery is braced and slows the walk to 0.85 m/s.
    #[test]
    fn per13a_bands() {
        assert_eq!(Carry::of(Kilograms::new(25.0)), Carry::TwoHand);
        assert!((foot_load(Kilograms::new(25.0)).value() - 245.166_25).abs() < 1e-9);
        assert!(matches!(Carry::of(Kilograms::new(60.0)), Carry::Refused { .. }));
        let battery = Carry::of(Kilograms::new(35.0));
        assert_eq!(battery, Carry::Braced);
        assert!((battery.speed(MetersPerSecond::new(1.4)).value() - 0.85).abs() < 1e-12);
        assert!(Carry::of(Kilograms::new(5.0)).climbs() && !Carry::TwoHand.climbs());
    }
}
