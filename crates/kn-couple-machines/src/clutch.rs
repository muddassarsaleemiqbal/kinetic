//! A dry clutch that heats, fades and wears (`machines-drivetrain.md` §2.2, `damage-wear-wear-faults.md` §2.3): the
//! pedal's travel through its cover to the clamp, its slip into the iron it rubs on, and its facings' friction and wear
//! back on the clutch in the driveline.
//!
//! Each step, [`DryClutch::press`] sets the clutch's clamp from the release bearing's travel and the discs' wear, and
//! its friction from the faces' heat, glaze and oil; the driveline steps; [`DryClutch::settle`] takes what it slipped
//! into heat, wear and glaze. So a clutch held slipping fades, slips the more for it, and burns.

use kn_drivetrain::clutch::{Clutch, Cover};
use kn_drivetrain::{Driveline, Handle};
use kn_units::{Joules, Kelvin, Meters, NewtonMeters, Newtons, RadiansPerSecond, Seconds, SquareMeters};
use kn_wear::Clutch as Facing;

mod iron;

use iron::{Iron, film};

/// A dry clutch's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DryClutchSpec {
    /// Its cover.
    pub cover: Cover,
    /// Its facings, their wear, glaze and oil.
    pub facing: Facing,
    /// The pressure plate's depth.
    pub plate: Meters,
    /// The flywheel's depth behind its face.
    pub flywheel: Meters,
}

/// How a dry clutch stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ClutchState {
    /// As it should be.
    Sound,
    /// Hot enough that its friction falls, and smoking.
    Fading,
    /// Its facings glazed: it keeps the loss when cool.
    Glazed,
    /// Its facings gone, the rivets on the iron.
    Spent,
}

/// A dry clutch's cover, facings and iron, on a clutch in a driveline.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DryClutch {
    spec: DryClutchSpec,
    clutch: Handle<Clutch>,
    facing: Facing,
    plate: Iron,
    flywheel: Iron,
    travel: Meters,
    seen: f64,
    given: f64,
}

impl DryClutch {
    /// The cover, facings and iron of `spec` on `clutch`, all at `start`, the pedal up. The clutch's own friction is
    /// what `spec`'s new cool facing gives.
    #[must_use]
    pub fn new(spec: DryClutchSpec, clutch: Handle<Clutch>, start: Kelvin) -> Self {
        let area = SquareMeters::new(spec.facing.area());
        Self {
            spec,
            clutch,
            facing: spec.facing,
            plate: Iron::new(area, spec.plate, start),
            flywheel: Iron::new(area, spec.flywheel, start),
            travel: Meters::ZERO,
            seen: 0.0,
            given: 0.0,
        }
    }

    /// Before the driveline's step: sets the clutch's clamp with the release bearing pushed `travel`, and its friction.
    pub fn press(&mut self, line: &mut Driveline, travel: Meters) {
        self.travel = travel;
        let (clamp, grip) = (self.clamp(), self.grip());
        if let Some(c) = line.get_mut(self.clutch) {
            c.set_clamp(clamp);
            c.set_grip(grip);
        }
    }

    /// After the driveline's step of `dt`: the slip's heat goes half into each iron face and wears the facings, and the
    /// iron, turning at `speed`, cools in the housing's `air`.
    pub fn settle(&mut self, line: &Driveline, speed: RadiansPerSecond, air: Kelvin, dt: Seconds) {
        let made = line.get(self.clutch).map_or(self.seen, |c| c.slip_energy().value());
        let slip = (made - self.seen).max(0.0);
        self.seen = made;
        if slip > 0.0 {
            self.facing.slip(Joules::new(slip), self.face());
        }
        let film = film(self.spec.facing.outer.value(), speed.value());
        for iron in [&mut self.plate, &mut self.flywheel] {
            self.given += iron.step(0.5 * slip, air, film, dt.value());
        }
    }

    /// The rubbing faces' temperature: the hotter one's.
    #[must_use]
    pub fn face(&self) -> Kelvin {
        let (plate, flywheel) = (self.plate.face(), self.flywheel.face());
        if plate.value() > flywheel.value() { plate } else { flywheel }
    }

    /// The pressure plate's mean temperature.
    #[must_use]
    pub fn plate(&self) -> Kelvin {
        Kelvin::new(self.plate.mean()).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The facings, their wear, glaze and oil.
    #[must_use]
    pub const fn facing(&self) -> &Facing {
        &self.facing
    }

    /// The facings, to spill oil on them.
    pub const fn facing_mut(&mut self) -> &mut Facing {
        &mut self.facing
    }

    /// Fits a new disc: a service insert swapped.
    pub fn renew(&mut self) {
        self.facing.renew();
    }

    /// Its cover.
    #[must_use]
    pub const fn cover(&self) -> &Cover {
        &self.spec.cover
    }

    /// The clamp on the disc at the bearing's travel now.
    #[must_use]
    pub fn clamp(&self) -> Newtons {
        self.spec.cover.clamp(self.travel, self.facing.thinned())
    }

    /// The friction it has now over its new cool facing's.
    #[must_use]
    pub fn grip(&self) -> f64 {
        self.facing.friction_at(self.face()) / self.spec.facing.friction.max(1e-9)
    }

    /// The torque it holds with the pedal up, hot and worn as it is: under the engine's, it slips under full throttle.
    #[must_use]
    pub fn holds(&self, line: &Driveline) -> NewtonMeters {
        let up = self.spec.cover.clamp(Meters::ZERO, self.facing.thinned()).value();
        let Some(c) = line.get(self.clutch) else { return NewtonMeters::ZERO };
        let now = c.clamp_for(NewtonMeters::new(1.0)).value();
        NewtonMeters::new(if now > 0.0 { up / now } else { 0.0 })
    }

    /// The heat its iron has given the housing's air.
    #[must_use]
    pub const fn given(&self) -> Joules {
        Joules::new(self.given)
    }

    /// The heat its iron holds over 0 K.
    #[must_use]
    pub fn heat(&self) -> Joules {
        Joules::new(self.plate.heat() + self.flywheel.heat())
    }

    /// How it stands.
    #[must_use]
    pub fn state(&self) -> ClutchState {
        if self.facing.on_rivets() {
            ClutchState::Spent
        } else if self.face().value() > self.spec.facing.fade.value() {
            ClutchState::Fading
        } else if self.facing.glazed() {
            ClutchState::Glazed
        } else {
            ClutchState::Sound
        }
    }
}

#[cfg(test)]
mod tests;
