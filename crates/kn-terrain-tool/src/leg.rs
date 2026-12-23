//! What holds a soil tool's leg to its work and lets it go over a stone (`docs/catalogue/farm.md`, Tine; `docs/decisions.md` §980).
//!
//! The leg hangs from a pin in the implement's frame, its point under the pin, against a stop. The soil pushes the point back; what holds the
//! leg to its stop is one of three things.
//!
//! - **A shear bolt.** It holds up to its shanks' ultimate shear strength, `0.6 f_u A` a plane (EN 1993-1-8, Table 3.4), at its arm from the
//!   pin. Past that it is in two, and the leg trails until somebody fits another.
//! - **A strut** ([`Strut`]) between an eye on the frame and one on the leg's head, over the pin. As the point swings back the head swings
//!   forward and shortens it, and the torque it holds with is its push times `−dL/dθ` (virtual work). Past the torque it stands with at rest the
//!   leg trips, and when the stone is behind it the strut pushes it back down. As the leg rises, the strut comes nearer to
//!   pointing at the pin, so the leg weighs on the stone with less than it tripped at. Its push is
//!   - a **spring's**, which stiffens as it is pressed, or
//!   - an **oil ram's** on an accumulator's gas: `p V^n = const` with `n = 1.4` over a trip of a second (Esposito, *Fluid Power with Applications*,
//!     7th ed., section 7.10), of the gas that is left in it. One that has leaked holds the leg with less.
//!
//! Makers set the point's release from 640 to 1,800 kgf on springs and rams, and have a bolt go at 4,500 (Kverneland, *Auto-reset* and *Shearbolt*
//! ploughs, 2012).

use kn_units::{Meters, NewtonMeters, Newtons, NewtonsPerMeter, Pascals, Radians, SquareMeters};

/// A standard atmosphere, Pa (ISO 2533): gauge zero.
const ATMOSPHERE: f64 = 101_325.0;
/// Nitrogen's exponent, pressed too quickly to give up its heat.
const ADIABATIC: f64 = 1.4;
/// A steel bolt's ultimate shear strength over its tensile one (EN 1993-1-8, Table 3.4).
const SHEAR: f64 = 0.6;
/// The least share of its volume that a gas is pressed to.
const PRESSED: f64 = 0.05;

/// A bolt through the leg and the frame.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bolt {
    /// Its shank's section.
    pub area: SquareMeters,
    /// What its steel breaks at, pulled.
    pub ultimate: Pascals,
    /// How many planes it is sheared on.
    pub planes: u32,
    /// How far it stands from the leg's pin.
    pub arm: Meters,
}

/// The two eyes of a strut, each from the leg's pin: how far ahead and how far up, m, with the leg at its stop.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strut {
    /// The eye on the frame.
    pub frame: [f64; 2],
    /// The eye on the leg's head.
    pub head: [f64; 2],
}

/// What pushes a strut out.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Push {
    /// A spring.
    Spring {
        /// Its push with the leg at its stop.
        rest: Newtons,
        /// How much more it pushes the shorter it is.
        rate: NewtonsPerMeter,
    },
    /// A ram on an accumulator.
    Gas {
        /// The ram's bore.
        bore: SquareMeters,
        /// The gas over the oil with the leg at its stop, m³.
        volume: f64,
        /// Its gauge pressure then, as it was set.
        pressure: Pascals,
        /// The share of the gas that has not leaked.
        kept: f64,
    },
}

/// What holds a leg.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Guard {
    /// A shear bolt.
    Bolt(Bolt),
    /// A strut that lets the leg swing and sets it again.
    Reset(Strut, Push),
}

impl Strut {
    /// How long it is with the leg swung back by `swung`, m, and how much shorter a radian more makes it, m.
    #[must_use]
    pub fn at(&self, swung: Radians) -> [f64; 2] {
        let (s, c) = (libm::sin(swung.value()), libm::cos(swung.value()));
        let [ahead, up] = self.head;
        // The head swings forward and down.
        let head = [ahead * c + up * s, up * c - ahead * s];
        let along = [self.frame[0] - head[0], self.frame[1] - head[1]];
        let long = libm::hypot(along[0], along[1]);
        [long, (along[0] * head[1] - along[1] * head[0]) / long.max(1e-9)]
    }
}

impl Push {
    /// Its push once it is `shorter` metres shorter than at rest.
    #[must_use]
    pub fn force(&self, shorter: Meters) -> Newtons {
        let x = shorter.value();
        Newtons::new(match *self {
            Self::Spring { rest, rate } => (rest.value() + rate.value() * x).max(0.0),
            Self::Gas { bore, volume, pressure, kept } => {
                let left = (1.0 - bore.value() * x / volume).max(PRESSED);
                let gas = (pressure.value() + ATMOSPHERE) * kept * libm::pow(left, -ADIABATIC);
                (gas - ATMOSPHERE).max(0.0) * bore.value()
            }
        })
    }
}

impl Guard {
    /// An M16 bolt of grade 8.8 in double shear, 0.17 m from the pin.
    pub const BOLT: Self = Self::Bolt(Bolt {
        area: SquareMeters::new(2.01e-4),
        ultimate: Pascals::new(8.0e8),
        planes: 2,
        arm: Meters::new(0.17),
    });
    /// Where a plough leg's strut stands (chosen, for a head as high as a third of the leg).
    pub const STRUT: Strut = Strut { frame: [0.60, 0.12], head: [0.09, 0.235] };
    /// A leaf spring set to let the point of a leg 0.75 m long go at 1,100 kgf.
    pub const SPRING: Self =
        Self::Reset(Self::STRUT, Push::Spring { rest: Newtons::new(3.25e4), rate: NewtonsPerMeter::new(4.0e4) });
    /// A 50 mm ram on a litre of nitrogen at 165 bar: the same release.
    pub const RAM: Self = Self::Reset(
        Self::STRUT,
        Push::Gas { bore: SquareMeters::new(1.963e-3), volume: 1.0e-3, pressure: Pascals::new(1.655e7), kept: 1.0 },
    );

    /// The most torque about its pin that the leg, swung back by `swung`, is held to its work with.
    #[must_use]
    pub fn holds(&self, swung: Radians) -> NewtonMeters {
        NewtonMeters::new(match self {
            Self::Bolt(b) => SHEAR * b.ultimate.value() * b.area.value() * f64::from(b.planes) * b.arm.value(),
            Self::Reset(strut, push) => {
                let ([rest, _], [long, arm]) = (strut.at(Radians::new(0.0)), strut.at(swung));
                push.force(Meters::new(rest - long)).value() * arm
            }
        })
    }

    /// Lets `share` of its accumulator's gas out, where it has one.
    pub const fn leak(&mut self, share: f64) {
        if let Self::Reset(_, Push::Gas { kept, .. }) = self
            && share.is_finite()
        {
            *kept *= 1.0 - share.clamp(0.0, 1.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The push on the point of a leg `LONG` under its pin that a torque holds, kgf.
    const LONG: f64 = 0.75;
    fn at_point(torque: NewtonMeters) -> f64 {
        torque.value() / LONG / 9.806_65
    }

    /// Kverneland's figures: a bolt goes at 4,500 kgf at the point, and springs and rams let go between 640 and 1,800. The torque is what the strut's work
    /// says, `−dW/dθ`, all the way up. By hand, the ram a fifth of a litre shorter of gas pushes `1/0.8^1.4 = 1.367` times as hard; and with a quarter of its
    /// gas gone it lets go at a quarter less, by `0.75 × 166.5 − 1.01` over 165.5 bar.
    #[test]
    fn a_leg_is_held_as_its_makers_say() {
        let zero = Radians::new(0.0);
        let bolt = at_point(Guard::BOLT.holds(zero));
        assert!((bolt / 4_500.0 - 1.0).abs() < 0.02, "the bolt goes at {bolt} kgf");
        for guard in [Guard::SPRING, Guard::RAM] {
            let release = at_point(guard.holds(zero));
            assert!((release / 1_100.0 - 1.0).abs() < 0.01, "lets go at {release} kgf");
            let Guard::Reset(strut, push) = guard else { panic!("no strut") };
            let work = |t: f64| {
                let [rest, _] = strut.at(zero);
                let shorter = rest - strut.at(Radians::new(t))[0];
                let n = 2_000;
                let dx = shorter / f64::from(n);
                (0..n).map(|i| push.force(Meters::new((f64::from(i) + 0.5) * dx)).value() * dx).sum::<f64>()
            };
            for t in [0.2, 0.5, 0.8] {
                let slope = (work(t + 1e-3) - work(t - 1e-3)) / 2e-3;
                assert!((guard.holds(Radians::new(t)).value() / slope - 1.0).abs() < 1e-3, "at {t} rad");
            }
            let up = at_point(guard.holds(Radians::new(0.8)));
            println!("{release:.0} kgf at its stop, {up:.0} at 0.8 rad");
            assert!(up > 0.0 && up < 0.8 * release, "{up} kgf swung");
        }
        let Guard::Reset(_, ram) = Guard::RAM else { panic!("no ram") };
        let push = |x: f64| ram.force(Meters::new(x)).value() / 1.963e-3 + ATMOSPHERE;
        assert!((push(2.0e-4 / 1.963e-3) / push(0.0) - 1.3667).abs() < 1e-4);
        let mut low = Guard::RAM;
        low.leak(0.25);
        let share = low.holds(zero).value() / Guard::RAM.holds(zero).value();
        assert!((share - (0.75 * 166.513 - 1.013) / 165.5).abs() < 1e-3, "{share}");
    }
}
