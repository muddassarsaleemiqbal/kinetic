//! Plain pins, bushes and ball joints: Archard's law in pressure-and-sliding form,
//! dh = k · (F_r / (D L)) · (½ D |Δθ|), with the clearance growing by the depth worn (`damage-wear-wear-faults.md`
//! §2.4). Fresh grease keeps k at its greased value; a dry joint working in dust wears fifteen times faster.

use kn_units::{Meters, Newtons, Radians};

/// How much faster a dry, gritty joint wears than a greased one.
const DRY: f64 = 15.0;

/// A plain bush on a pin.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bush {
    /// The pin's diameter.
    pub diameter: Meters,
    /// The bush's length.
    pub length: Meters,
    /// The greased wear coefficient, in m²/N (m³ worn per newton-metre of sliding).
    pub wear: f64,
    /// The grease left, from 0 (dry) to 1 (fresh).
    pub grease: f64,
    /// The radial clearance when new.
    pub clearance: Meters,
    /// The depth worn so far, in metres.
    worn: f64,
}

impl Bush {
    /// A new, freshly greased bush.
    #[must_use]
    pub const fn new(diameter: Meters, length: Meters, wear: f64, clearance: Meters) -> Self {
        Self { diameter, length, wear, grease: 1.0, clearance, worn: 0.0 }
    }

    /// The wear coefficient at the present grease.
    #[must_use]
    pub fn wear_now(&self) -> f64 {
        self.wear * (DRY - (DRY - 1.0) * self.grease.clamp(0.0, 1.0))
    }

    /// Turns the pin through `turn` under a radial load, and gives the depth worn.
    pub fn turn(&mut self, load: Newtons, turn: Radians) -> Meters {
        let pressure = load.value().abs() / (self.diameter.value() * self.length.value());
        let slide = 0.5 * self.diameter.value() * turn.value().abs();
        let depth = self.wear_now() * pressure * slide;
        self.worn += depth;
        Meters::new(depth)
    }

    /// The radial clearance now: the joint's backlash.
    #[must_use]
    pub const fn clearance_now(&self) -> Meters {
        Meters::new(self.clearance.value() + self.worn)
    }
}
