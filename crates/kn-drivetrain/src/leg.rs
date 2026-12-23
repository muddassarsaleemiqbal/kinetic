//! A boat's drive leg, an outboard's or a stern drive's (`docs/catalogue/marine.md`, `drive_leg`): the dogs that put it in gear, and the
//! rubber in its screw's hub.
//!
//! **The dogs.** A sleeve on the screw's shaft slides between two bevel gears that the engine always turns, one each way. It has the time
//! that the gap between their dogs takes to pass to get in: at a difference of `Δ` and a gap of `γ` it is `x = ½ (F/m) (γ/Δ)²` deep when
//! their flanks meet (G. Bóka, L. Trencséni, B. Márialigeti and J. Lovas, "Face dog clutch engagement at low mismatch speed", *Periodica
//! Polytechnica Transportation Engineering* 38, 2010). If what is left of the flank there bears the blow, `T = Δ √(k I)`, they are in, and go
//! on in. If not they are thrown back, and the corners lose what a twentieth of the sleeve's own energy, `½ J Δ²`, chips off hardened steel at
//! its hardness (the share is this project's). So a cold engine at its idle goes in at the first try, one that races grinds, and every grind makes the next one worse.
//!
//! **Out of gear.** The load holds the dogs in by their friction, `μ T / r`, more than a hand moves, so a leg comes out of gear only with the
//! throttle back. Rounded corners turn some of the load along the shaft: past what the flanks' taper, their friction and the shift's detent
//! hold, it jumps out of gear by itself.
//!
//! **The hub.** The screw rides on a rubber bush pressed into it. It twists by `T / k`, lets go past what its press fit holds and slides on
//! at less; the rubber it burns as it slides is grip that it has no more. That is what it is for: a screw stopped at a stroke by a log leaves
//! the gears whole.

#[cfg(test)]
mod tests;

use kn_units::{
    Joules, KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian,
    Newtons, Pascals, Radians, RadiansPerSecond, Seconds,
};

/// The share of a knock's energy that chips the corners (estimate: the rest rings in the gears).
const CHIPS: f64 = 0.05;

/// The dogs' sleeve.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dogs {
    /// How many there are on each face.
    pub count: u32,
    /// The gap between them that the others drop into.
    pub gap: Radians,
    /// How far out from the shaft they bear, how wide they are there, and how deep they go in.
    pub size: [Meters; 3],
    /// The sleeve's mass and its inertia about the shaft.
    pub sleeve: (Kilograms, KilogramMetersSquared),
    /// What the shift pushes it with, and what its detent holds it with.
    pub pushed: [Newtons; 2],
    /// Their steel's yield strength and hardness.
    pub steel: [Pascals; 2],
    /// Their flanks' back taper, and their friction.
    pub holds: [f64; 2],
}

/// The rubber bush in the screw's hub.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hub {
    /// Its stiffness in twist, and its damping.
    pub twist: (NewtonMetersPerRadian, NewtonMeterSecondsPerRadian),
    /// The torque it lets go at, and what of that it carries as it slides.
    pub holds: (NewtonMeters, f64),
    /// The work of sliding that burns its grip to 1/e of itself.
    pub burns: Joules,
}

/// Which way it is asked to drive.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Gear {
    /// Not at all.
    #[default]
    Neutral,
    /// Ahead.
    Ahead,
    /// Astern.
    Astern,
}

impl Gear {
    const fn way(self) -> f64 {
        match self {
            Self::Neutral => 0.0,
            Self::Ahead => 1.0,
            Self::Astern => -1.0,
        }
    }
}

/// What turns on one side of the leg, at the screw's shaft: its speed, the torque on it now, how that falls as it turns faster, and its inertia.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Side {
    /// Its speed.
    pub speed: RadiansPerSecond,
    /// The torque that speeds it up.
    pub torque: NewtonMeters,
    /// What it loses of that for each rad/s.
    pub damping: NewtonMeterSecondsPerRadian,
    /// Its inertia.
    pub inertia: KilogramMetersSquared,
}

/// What a step did.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Turned {
    /// The bevel gears' speed, as the engine turns them, and the screw's.
    pub speeds: [RadiansPerSecond; 2],
    /// The torque the leg put on the screw.
    pub torque: NewtonMeters,
    /// How often the dogs struck and were thrown back.
    pub knocks: f64,
    /// Whether the hub slid.
    pub slid: bool,
}

/// The leg.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Leg {
    /// Its dogs.
    pub dogs: Dogs,
    /// Its hub.
    pub hub: Hub,
    /// The gear it is in.
    pub gear: Gear,
    /// How far back its dogs' corners are gone.
    pub chipped: Meters,
    /// What is left of its hub's grip, whole at one.
    pub grip: f64,
    twist: f64,
}

impl Leg {
    /// A new one, out of gear.
    #[must_use]
    pub const fn new(dogs: Dogs, hub: Hub) -> Self {
        Self { dogs, hub, gear: Gear::Neutral, chipped: Meters::ZERO, grip: 1.0, twist: 0.0 }
    }

    /// How deep the dogs get into each other's gap at a difference of `apart`.
    #[must_use]
    pub fn drops(&self, apart: RadiansPerSecond) -> Meters {
        let time = self.dogs.gap.value() / apart.value().abs().max(1e-6);
        let falls = 0.5 * self.dogs.pushed[0].value() / self.dogs.sleeve.0.value() * time * time;
        Meters::new(falls.min(self.dogs.size[2].value()))
    }

    /// How deep their flanks have to be in to bear `torque`.
    #[must_use]
    pub fn bears(&self, torque: NewtonMeters) -> Meters {
        let [radius, wide, _] = self.dogs.size.map(Meters::value);
        Meters::new(torque.value().abs() / (f64::from(self.dogs.count) * radius * wide * self.dogs.steel[0].value()))
    }

    /// The torque a gap closed at `apart` puts through it, its two sides swinging against each other on its hub.
    #[must_use]
    pub fn blow(&self, apart: RadiansPerSecond, inertias: [KilogramMetersSquared; 2]) -> NewtonMeters {
        let [a, b] = inertias.map(KilogramMetersSquared::value);
        let swung = apart.value().abs() * libm::sqrt(self.hub.twist.0.value() * a * b / (a + b));
        NewtonMeters::new(swung.min(self.hub.holds.0.value() * self.grip))
    }

    /// Turns it for `dt`, the `engine`'s side as it turns the gears (ahead) and the `screw`'s, `asked` for a gear.
    pub fn step(&mut self, engine: &Side, screw: &Side, asked: Gear, dt: Seconds) -> Turned {
        let mut out = Turned::default();
        self.shift(engine, screw, asked, dt.value(), &mut out);
        let way = self.gear.way();
        let (h, rubber) = (dt.value(), self.hub.twist);
        // Each side alone: `speed + torque h / I`, softened by its own damping.
        let free = |s: &Side| {
            let heavy = s.inertia.value() + h * s.damping.value();
            (s.speed.value() + h * s.torque.value() / heavy, h / heavy)
        };
        let ((geared, light), (turning, slight)) = (free(engine), free(screw));
        if way == 0.0 {
            self.twist = 0.0;
            out.speeds = [geared, turning].map(RadiansPerSecond::new);
            return out;
        }
        // The hub's spring and damper at the step's middle, both sides moving under it, which gives the spring back all it takes.
        let stiff = rubber.1.value() + 0.5 * h * rubber.0.value();
        let before = way * engine.speed.value() - screw.speed.value();
        let apart = 0.5 * (way * geared - turning + before);
        let mut torque = (rubber.0.value() * self.twist + stiff * apart) / (1.0 + 0.5 * stiff * (light + slight));
        let most = self.hub.holds.0.value() * self.grip;
        let slides = torque.abs() > most;
        if slides {
            torque = most * self.hub.holds.1 * torque.signum();
        }
        let ends = [geared - way * light * torque, turning + slight * torque];
        let slip = way * ends[0] - ends[1];
        if slides {
            self.twist = torque / rubber.0.value();
            self.grip *= libm::exp(-(torque * slip * h).abs() / self.hub.burns.value());
        } else {
            self.twist += 0.5 * h * (slip + before);
        }
        out.speeds = ends.map(RadiansPerSecond::new);
        out.torque = NewtonMeters::new(torque);
        out.slid = slides;
        out
    }

    /// The dogs: out by hand or by themselves, or in.
    fn shift(&mut self, engine: &Side, screw: &Side, asked: Gear, h: f64, out: &mut Turned) {
        let dogs = self.dogs;
        let [radius, wide, deep] = dogs.size.map(Meters::value);
        let [push, detent] = dogs.pushed.map(Newtons::value);
        let [taper, friction] = dogs.holds;
        if self.gear != Gear::Neutral {
            let flank = self.hub.twist.0.value() * self.twist.abs() / radius;
            let turned = flank * (self.chipped.value() / deep).min(1.0);
            let kept = flank * (taper + friction);
            let pulled = if asked == self.gear { 0.0 } else { push };
            if pulled + turned > kept + detent {
                self.gear = Gear::Neutral;
            }
            return;
        }
        if asked == Gear::Neutral {
            return;
        }
        let apart = RadiansPerSecond::new(asked.way() * engine.speed.value() - screw.speed.value());
        let left = self.drops(apart).value() - self.chipped.value();
        if left >= self.bears(self.blow(apart, [engine.inertia, screw.inertia])).value() {
            self.gear = asked;
            return;
        }
        // Thrown back at every dog that comes past.
        let count = f64::from(dogs.count);
        out.knocks = count * apart.value().abs() * h / core::f64::consts::TAU;
        let energy = CHIPS * 0.5 * dogs.sleeve.1.value() * apart.value() * apart.value();
        let lost = out.knocks * energy / dogs.steel[1].value();
        let chipped = self.chipped.value();
        self.chipped = Meters::new(libm::sqrt(chipped * chipped + 2.0 * lost / (count * wide)).min(deep));
    }
}
