//! An independent tractor PTO (`pto_tractor`, `machines-drivetrain.md` §5.3; ISO 500-1): a wet clutch on the engine's
//! shaft driving the PTO stub through its selected gear, a wet brake on the stub, and the soft-start that ramps the
//! clutch's apply pressure so a heavy implement comes up to speed without pulling the engine down or shearing its
//! bolt, then gives it full pressure once the clutch has locked (Renius, *Fundamentals of Tractor Design*, 2020, ch.
//! 5). The ramp is straight in pressure; its time is the caller's. The implement's own driveline (its shear bolt and overrunning
//! clutch) is built of [`ShearBolt`](crate::clutch::ShearBolt) and [`Freewheel`](crate::clutch::Freewheel).

mod geared;

pub use geared::GearedPto;

use kn_units::{NewtonMeters, Pascals, Seconds};

use crate::clutch::{WetClutch, WetSpec};
use crate::line::{Driveline, Motion, Part, Plan, Shaft, Solved};

/// What the operator has asked of the PTO.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum State {
    /// Clutch open, brake on.
    Off,
    /// Clutch ramping up or held, brake off.
    On,
}

/// An independent PTO.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct TractorPto {
    clutch: WetClutch,
    brake: WetClutch,
    full: f64,
    brake_full: f64,
    soft: f64,
    state: State,
    since: f64,
    synced: bool,
}

impl TractorPto {
    /// A PTO from `engine` to `stub` at `ratio = ω_engine / ω_stub` (the 540 or 1000 rpm gear at the engine's PTO
    /// speed), its clutch's capacity `capacity` on the engine's side reached over `soft` seconds, and its brake
    /// holding `brake` on the stub. Off, with its brake on.
    pub fn new(
        line: &mut Driveline,
        (engine, stub): (Shaft, Shaft),
        ratio: f64,
        (clutch, capacity): (WetSpec, NewtonMeters),
        (brake, holding): (WetSpec, NewtonMeters),
        soft: Seconds,
    ) -> Self {
        let clutch = WetClutch::geared(line, engine, Some((stub, ratio)), clutch);
        let brake = WetClutch::new(line, stub, None, brake);
        let full = clutch.pressure_for(capacity).value();
        let brake_full = brake.pressure_for(holding).value();
        let mut pto = Self {
            clutch,
            brake,
            full,
            brake_full,
            soft: soft.value().max(0.0),
            state: State::Off,
            since: 0.0,
            synced: false,
        };
        pto.apply();
        pto
    }

    /// Engages it: the brake lets go and the clutch's pressure ramps toward full over the soft-start's time, going to
    /// full at once when the clutch locks.
    pub fn engage(&mut self) {
        if self.state == State::Off {
            self.state = State::On;
            self.since = 0.0;
            self.synced = false;
            self.apply();
        }
    }

    /// Disengages it: the clutch opens and the brake stops the stub.
    pub fn disengage(&mut self) {
        self.state = State::Off;
        self.apply();
    }

    /// Whether it is engaged.
    #[must_use]
    pub fn engaged(&self) -> bool {
        self.state == State::On
    }

    /// The clutch.
    #[must_use]
    pub const fn clutch(&self) -> &WetClutch {
        &self.clutch
    }

    /// The brake.
    #[must_use]
    pub const fn brake(&self) -> &WetClutch {
        &self.brake
    }

    /// Sets the packs' pressures for the state and the time since engaging.
    fn apply(&mut self) {
        let (clutch, brake) = match self.state {
            State::Off => (0.0, self.brake_full),
            State::On => {
                let ramp = if self.soft > 0.0 && !self.synced { (self.since / self.soft).min(1.0) } else { 1.0 };
                (ramp * self.full, 0.0)
            }
        };
        self.clutch.set_pressure(Pascals::new(clutch));
        self.brake.set_pressure(Pascals::new(brake));
    }
}

impl Part for TractorPto {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        if self.state == State::On {
            self.since += motion.step();
        }
        self.apply();
        self.clutch.prepare(motion, plan);
        self.brake.prepare(motion, plan);
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        self.clutch.settle(motion, solved);
        self.brake.settle(motion, solved);
        self.synced |= self.state == State::On && self.clutch.plates().sticking();
    }

    fn heat(&self) -> f64 {
        self.clutch.heat() + self.brake.heat()
    }
}
