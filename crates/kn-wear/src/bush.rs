//! Plain pins, bushes and ball joints: Archard's law in pressure-and-sliding form,
//! dh = k · (F_r / (D L)) · (½ D |Δθ|), with the clearance growing by the depth worn (`damage-wear-wear-faults.md`
//! §2.4). Fresh grease keeps k at its greased value; a dry joint working in dust wears fifteen times faster.
//!
//! **A ball joint** ([`BallStud`]) is kept in its socket by the lip rolled over its ball. As ball and lining wear the ball stands
//! smaller in that lip, and what pulls it out falls in step, from tens of kilonewtons new to nothing once it has worn by the
//! lip's own overlap: the wheel it steers folds under the car.

use kn_units::{Meters, Newtons, Radians};

/// How much faster a dry, gritty joint wears than a greased one.
const DRY: f64 = 15.0;
/// A plain bush's coefficient of friction freshly greased and dry (**estimates** in the usual ranges, 0.08 to 0.12 and 0.2 to 0.4, for hard steel
/// or bronze under some megapascals).
const RUBS: (f64, f64) = (0.1, 0.3);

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

    /// Its coefficient of friction at the present grease.
    #[must_use]
    pub fn friction_now(&self) -> f64 {
        let (greased, dry) = RUBS;
        dry - (dry - greased) * self.grease.clamp(0.0, 1.0)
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

/// A ball stud in its socket: a steering rod's or a suspension arm's.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BallStud {
    /// The ball's wear in its socket: its diameter for both of a bush's sizes.
    pub bush: Bush,
    /// How far the lip stands in over the ball's radius.
    pub lip: Meters,
    /// What pulls a new one out of its socket.
    pub pull_out: Newtons,
}

impl BallStud {
    /// A car's lower arm's: a 27 mm ball with 0.05 mm of play, wearing 5 × 10⁻¹⁶ m²/N greased, a lip 0.8 mm over it and 25 kN to
    /// pull it out (estimates of its class).
    #[must_use]
    pub const fn car() -> Self {
        let ball = Meters::new(0.027);
        let bush = Bush::new(ball, ball, 5e-16, Meters::new(5e-5));
        Self { bush, lip: Meters::new(8e-4), pull_out: Newtons::new(25e3) }
    }

    /// What pulls it out now.
    #[must_use]
    pub fn holds(&self) -> Newtons {
        let worn = self.bush.clearance_now().value() - self.bush.clearance.value();
        let left = if self.lip.value() > 0.0 { 1.0 - worn / self.lip.value() } else { 0.0 };
        self.pull_out * left.max(0.0)
    }
}
