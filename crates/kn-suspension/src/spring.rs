//! Springs of round bar in torsion: a coil, a torsion bar and an anti-roll bar. The rates and stresses are the elementary
//! ones of a bar twisted and bent (EN 13906-1 has the coil's).

use core::f64::consts::PI;

use kn_units::{Meters, NewtonMeters, NewtonMetersPerRadian, Newtons, NewtonsPerMeter, Pascals, Radians};

use crate::Push;

/// Spring steel's shear modulus, Pa (EN 13906-1's for 51CrV4).
pub const SHEAR: f64 = 78.5e9;
/// And its Young's modulus, Pa.
pub const YOUNG: f64 = 206e9;
/// How much stiffer a coil's wire lying on the next one is than the coil: an estimate, stiff enough to stop it.
const BOUND: f64 = 30.0;

/// A round bar: its diameter and its bore's.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bar {
    /// Its outside diameter.
    pub diameter: Meters,
    /// Its bore's, nothing for a solid one.
    pub bore: Meters,
}

impl Bar {
    /// A solid bar.
    #[must_use]
    pub const fn solid(diameter: Meters) -> Self {
        Self { diameter, bore: Meters::new(0.0) }
    }

    /// Its section's polar moment, m⁴.
    fn polar(self) -> f64 {
        let four = |d: Meters| d.value() * d.value() * d.value() * d.value();
        PI / 32.0 * (four(self.diameter) - four(self.bore)).max(0.0)
    }

    /// The shear at its skin under a torque.
    #[must_use]
    pub fn shear(self, torque: NewtonMeters) -> Pascals {
        let polar = self.polar();
        Pascals::new(if polar > 0.0 { torque.value().abs() * 0.5 * self.diameter.value() / polar } else { 0.0 })
    }
}

/// A coil spring, its ends closed and ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coil {
    /// Its wire's diameter.
    pub wire: Meters,
    /// Its coils' mean diameter.
    pub coil: Meters,
    /// Its active coils; one more at each end lies dead on its seat.
    pub active: f64,
    /// Its length with nothing on it.
    pub free: Meters,
    /// The turns that lie dead on the next one besides its ends', where it has broken.
    #[serde(default)]
    pub dead: f64,
}

impl Coil {
    /// Its rate, `G d⁴ / (8 D³ n)`.
    #[must_use]
    pub fn rate(&self) -> NewtonsPerMeter {
        let (d, big) = (self.wire.value(), self.coil.value());
        NewtonsPerMeter::new(SHEAR * d * d * d * d / (8.0 * big * big * big * self.active))
    }

    /// How long it is with every coil on the next.
    #[must_use]
    pub fn solid(&self) -> Meters {
        self.wire * (self.active + 2.0 + self.dead)
    }

    /// Its push at `length` between its seats: nothing where they are further apart than it is long, and the wire's own
    /// where its coils are bound.
    #[must_use]
    pub fn push(&self, length: Meters) -> Push {
        let rate = self.rate().value();
        let squeezed = (self.free - length).value();
        if squeezed <= 0.0 {
            return Push::default();
        }
        let bound = (self.solid() - length).value().max(0.0);
        let stiffness = if bound > 0.0 { rate * (1.0 + BOUND) } else { rate };
        Push { force: rate * squeezed + rate * BOUND * bound, stiffness, damping: 0.0 }
    }

    /// The shear in its wire under `force`, most at the inside of the coil: `8 F D / (π d³)` by Bergsträsser's factor for the
    /// wire's bend, `(w + 0.5) / (w − 0.75)` at `w = D/d` (EN 13906-1).
    #[must_use]
    pub fn shear(&self, force: Newtons) -> Pascals {
        let (d, big) = (self.wire.value(), self.coil.value());
        let index = big / d;
        let bend = (index + 0.5) / (index - 0.75).max(0.1);
        Pascals::new(bend * 8.0 * force.value().abs() * big / (PI * d * d * d))
    }
}

/// A torsion bar: a bar twisted along its length.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Torsion {
    /// Its bar.
    pub bar: Bar,
    /// The length of it that twists.
    pub length: Meters,
}

impl Torsion {
    /// Its rate, `G J / L`.
    #[must_use]
    pub fn rate(&self) -> NewtonMetersPerRadian {
        NewtonMetersPerRadian::new(SHEAR * self.bar.polar() / self.length.value())
    }

    /// Its torque twisted by `angle`.
    #[must_use]
    pub fn torque(&self, angle: Radians) -> NewtonMeters {
        NewtonMeters::new(self.rate().value() * angle.value())
    }
}

/// An anti-roll bar: a bar across the vehicle, bent back into an arm at each end.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AntiRoll {
    /// Its bar.
    pub bar: Bar,
    /// The span of it that twists.
    pub span: Meters,
    /// Each arm's length.
    pub arm: Meters,
}

impl AntiRoll {
    /// Its rate at one arm's end, a metre one end moves past the other: the twist of its span and the bend of its two arms,
    /// one after the other, `1/k = a² L / (G J) + 2 a³ / (3 E I)`.
    #[must_use]
    pub fn rate(&self) -> NewtonsPerMeter {
        let (polar, a) = (self.bar.polar(), self.arm.value());
        if polar <= 0.0 {
            return NewtonsPerMeter::new(0.0);
        }
        let twist = a * a * self.span.value() / (SHEAR * polar);
        let bend = 2.0 * a * a * a / (3.0 * YOUNG * 0.5 * polar);
        NewtonsPerMeter::new(1.0 / (twist + bend))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_coils_rate_and_its_binding() {
        // 14 mm wire on a 120 mm coil, 6 active: 78.5e9 × 0.014⁴ / (8 × 0.12³ × 6) = 36.4 kN/m by hand.
        let [wire, coil, free] = [0.014, 0.12, 0.36].map(Meters::new);
        let c = Coil { wire, coil, active: 6.0, free, dead: 0.0 };
        assert!((c.rate().value() - 36_358.0).abs() < 40.0, "{}", c.rate().value());
        assert!(c.push(Meters::new(0.37)) == Push::default());
        assert!((c.push(Meters::new(0.26)).force - 3_635.8).abs() < 5.0);
        // Solid at eight wires, 112 mm: past it the coil stops.
        let (at, past) = (c.push(Meters::new(0.112)), c.push(Meters::new(0.110)));
        assert!(past.force - at.force > 2e-3 * 36_358.0 * 30.0, "{} {}", at.force, past.force);
        // 4 kN shears its wire at 8 × 4000 × 0.12 / (π 0.014³) = 445 MPa, and 1.16 of that inside the coil.
        assert!(
            (c.shear(Newtons::new(4e3)).value() / 1e6 - 517.0).abs() < 3.0,
            "{}",
            c.shear(Newtons::new(4e3)).value()
        );
    }

    #[test]
    fn an_anti_roll_bars_rate() {
        // 24 mm solid, 1.1 m across, 0.25 m arms: J = 3.257e-8, twist 0.0625 × 1.1 / (78.5e9 J) = 2.689e-5,
        // bend 2 × 0.015625 / (3 × 206e9 × 1.6286e-8) = 3.105e-6: 33.3 kN/m.
        let b = AntiRoll { bar: Bar::solid(Meters::new(0.024)), span: Meters::new(1.1), arm: Meters::new(0.25) };
        assert!((b.rate().value() - 33_340.0).abs() < 60.0, "{}", b.rate().value());
        let hollow = Bar { diameter: Meters::new(0.024), bore: Meters::new(0.016) };
        let share = AntiRoll { bar: hollow, ..b }.rate().value() / b.rate().value();
        assert!((share - (1.0 - 16.0 / 81.0)).abs() < 1e-9, "{share}");
    }

    #[test]
    fn a_torsion_bars_rate() {
        // 26 mm, 1.2 m long: G J / L = 78.5e9 × 4.486e-8 / 1.2 = 2.935 kN·m/rad.
        let t = Torsion { bar: Bar::solid(Meters::new(0.026)), length: Meters::new(1.2) };
        assert!((t.rate().value() - 2_935.0).abs() < 3.0, "{}", t.rate().value());
        assert!((t.torque(Radians::new(0.1)).value() - 293.5).abs() < 0.5);
    }
}
