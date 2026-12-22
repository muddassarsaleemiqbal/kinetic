//! An impact mechanism's blows on a nut (an impact wrench's; Bickford, *Introduction to the Design and Behavior of Bolted Joints*,
//! 4th ed., ch. 7).
//!
//! **A blow** is a hammer of inertia `J` run up to speed `ω` against the anvil, the socket and the nut behind it, a spring of
//! stiffness `k`. While the nut holds, the torque it feels rises to `ω √(k J)`, that of all the hammer's energy in the spring. If its
//! friction holds more than that the hammer springs back and nothing has turned, however long one goes on: this is why a
//! wrench on a long thin hose does not undo a nut that it undoes at the compressor. If not, the nut gives at its own torque
//! `T` and turns until the rest of the energy is spent,
//!
//! `½ J ω² = T₁² / 2k + ∫ T dθ`,
//!
//! `T₁` the torque it stops at. Tightening, `T` rises with each turn, so the blows bring it up to `ω √(k J)` and no further, and that torque,
//! not the hand's, is what the bolt has got: a wheel nut due 110 N·m is given several times that.

use kn_units::{KilogramMetersSquared, NewtonMeters, Radians, RadiansPerSecond};

use super::Nut;

/// The share of its speed the hammer keeps from the spring's push back (estimate).
const REBOUND: f64 = 0.3;
/// The furthest a blow turns a nut: the hammer's next jaw comes round.
const MOST: f64 = core::f64::consts::PI;

/// An impact mechanism.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ImpactDrive {
    /// The hammer's inertia with the rotor that drives it.
    pub hammer: KilogramMetersSquared,
    /// The twist stiffness of its anvil and socket, N·m/rad.
    pub stiffness: f64,
}

/// What a blow did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blow {
    /// The most torque the nut felt.
    pub torque: NewtonMeters,
    /// How far it turned.
    pub turned: Radians,
    /// The hammer's speed after it, back from the anvil.
    pub after: RadiansPerSecond,
}

impl ImpactDrive {
    /// The most torque a blow at `speed` can give.
    #[must_use]
    pub fn most(&self, speed: RadiansPerSecond) -> NewtonMeters {
        NewtonMeters::new(speed.value().abs() * kn_math::det::sqrt(self.stiffness * self.hammer.value()))
    }

    /// Strikes `nut` with the hammer at `speed`, tightening it or undoing it.
    pub fn strike(&self, speed: RadiansPerSecond, nut: &mut Nut, tighten: bool) -> Blow {
        let (k, w) = (kn_math::det::max(self.stiffness, 1.0), speed.value().abs());
        let energy = 0.5 * self.hammer.value() * w * w;
        let holds = nut.resists(tighten).value();
        let stored = holds * holds / (2.0 * k);
        let after = RadiansPerSecond::new(-REBOUND * w);
        if energy <= stored {
            return Blow { torque: self.most(speed), turned: Radians::ZERO, after };
        }
        // Its torque over the turn, `T = holds + rises θ`: undoing, it falls away, and is taken as it began.
        let rises = if tighten { nut.stiffens() } else { 0.0 };
        let give = 1.0 + rises / k;
        let (a, b, c) = (0.5 * rises * give, holds * give, energy - stored);
        let turned = if a > 0.0 {
            (kn_math::det::sqrt(b * b + 4.0 * a * c) - b) / (2.0 * a)
        } else if b > 0.0 {
            c / b
        } else {
            MOST
        };
        let turned = Radians::new(kn_math::det::min(turned, MOST));
        nut.turn(if tighten { turned } else { Radians::new(-turned.value()) });
        Blow { torque: NewtonMeters::new(holds + rises * turned.value()), turned, after }
    }
}
