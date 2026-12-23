//! An aeroplane's control run (`docs/catalogue/controls.md`, `control_cable`: "aircraft control cables on pulleys"; `air-water-aero.md` §2.3: "a
//! snapped control cable lets the aileron float freely to its zero-hinge-moment angle").
//!
//! A surface hangs on two cables, one that pulls it each way, from the quadrant the pilot holds to its horn. A cable only pulls. Both are rigged
//! tight, so that neither goes slack before the air's hinge moment is what the rigging holds; so long as they are, the two together are the
//! spring between stick and surface: `2 k r²`. Past that one hangs loose and half of it is left.
//!
//! - **Cold slackens them.** The airframe is aluminium and shrinks twice as much as steel cable, so what was rigged at 20 °C is less by `Δα ΔT A E`: every
//!   maker's manual has a chart of tension against temperature (FAA AC 43.13-1B, §7-149 on, "cable tension adjustment"). Loose on both sides, the surface has play.
//! - **A parted cable** leaves the other to pull its one way; the other way there is only the air.

use kn_units::{Kelvin, Meters, NewtonMeters, NewtonMetersPerRadian, Newtons, NewtonsPerMeter, Radians};

/// How much more an aluminium airframe grows than a steel cable, 1/K.
const GROWS: f64 = 23.0e-6 - 11.7e-6;
/// The day it is rigged on, K.
const RIGGED: f64 = 293.15;

/// A cable's make: what it stretches by and what parts it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wire {
    /// Its section times its modulus.
    pub firm: Newtons,
    /// What parts it.
    pub breaks: Newtons,
}

impl Wire {
    /// 1/8 inch of 7 × 19 galvanised steel: 5.0 mm² of wire at some 95 GPa as laid (an estimate), 2 000 lbf (MIL-DTL-83420).
    pub const EIGHTH: Self = Self { firm: Newtons::new(4.7e5), breaks: Newtons::new(8_900.0) };
}

/// A run.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CableRun {
    /// Its cables' make.
    pub wire: Wire,
    /// How long each is, and the arm it pulls the surface by.
    pub long: Meters,
    /// See `long`.
    pub arm: Meters,
    /// What they are rigged at, at 20 °C.
    pub tight: Newtons,
    /// Whether the cable that pulls the surface toward its negative angles has parted, and the one toward its positive.
    pub parted: [bool; 2],
    /// What each pulls with now, N.
    pulls: [f64; 2],
}

impl CableRun {
    /// A run of `long` cables on an `arm`, rigged at `tight`.
    #[must_use]
    pub const fn new(wire: Wire, long: Meters, arm: Meters, tight: Newtons) -> Self {
        Self { wire, long, arm, tight, parted: [false; 2], pulls: [tight.value(); 2] }
    }

    /// One cable's stiffness.
    #[must_use]
    pub fn firm(&self) -> NewtonsPerMeter {
        NewtonsPerMeter::new(self.wire.firm.value() / self.long.value())
    }

    /// What both stand at with the stick and the surface together at `temperature`, below nothing where they hang loose.
    #[must_use]
    pub fn rigged(&self, temperature: Kelvin) -> Newtons {
        Newtons::new(self.tight.value() + GROWS * (temperature.value() - RIGGED) * self.wire.firm.value())
    }

    /// How far the surface goes free of a held stick at `temperature`, from side to side.
    #[must_use]
    pub fn play(&self, temperature: Kelvin) -> Radians {
        let loose = (-self.rigged(temperature).value()).max(0.0) / self.firm().value();
        Radians::new(2.0 * loose / self.arm.value())
    }

    /// What it turns a surface at `at` with, the stick held where it asks for `asked`, and how that falls for each radian the surface goes on. A cable
    /// pulled past its strength parts.
    pub fn turn(&mut self, asked: Radians, at: Radians, temperature: Kelvin) -> (NewtonMeters, NewtonMetersPerRadian) {
        let (arm, firm) = (self.arm.value(), self.firm().value());
        let rigged = self.rigged(temperature).value();
        let off = firm * arm * (asked - at).value();
        let (mut moment, mut stiff) = (0.0, 0.0);
        for ((way, parted), pull) in [-1.0, 1.0].into_iter().zip(&mut self.parted).zip(&mut self.pulls) {
            let pulled = rigged + way * off;
            *parted |= pulled > self.wire.breaks.value();
            *pull = if *parted { 0.0 } else { pulled.max(0.0) };
            moment += way * arm * *pull;
            if *pull > 0.0 {
                stiff += firm * arm * arm;
            }
        }
        (NewtonMeters::new(moment), NewtonMetersPerRadian::new(stiff))
    }

    /// What each cable pulls with, the one toward negative angles first.
    #[must_use]
    pub fn pulls(&self) -> [Newtons; 2] {
        self.pulls.map(Newtons::new)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 5 m of eighth-inch cable on a 90 mm horn, rigged at 180 N. By hand: 94 kN/m each, 1 523 N·m/rad for the two; 30 N·m of air turn it 1.13° off the stick;
    /// past 2 × 180 × 0.09 = 32.4 N·m the loose side hangs slack and what is left is half as stiff. Each kelvin takes 5.3 N, so they hang loose under
    /// −13.9 °C, and at −40 °C the surface has 1.88° of play.
    #[test]
    fn a_run_stretches_slackens_in_the_cold_and_parts() {
        let warm = Kelvin::new(RIGGED).unwrap();
        let new = || CableRun::new(Wire::EIGHTH, Meters::new(5.0), Meters::new(0.09), Newtons::new(180.0));
        let mut run = new();
        let held = |run: &mut CableRun, at: f64, t: Kelvin| {
            let (m, k) = run.turn(Radians::new(0.0), Radians::new(at.to_radians()), t);
            (m.value(), k.value())
        };
        let (moment, stiff) = held(&mut run, 1.13, warm);
        assert!((moment + 30.0).abs() < 0.2 && (stiff - 1_522.8).abs() < 0.1, "{moment} {stiff}");
        let (moment, stiff) = held(&mut run, 3.0, warm);
        assert!(run.pulls()[1].value() == 0.0 && (stiff - 761.4).abs() < 0.1, "{moment} {stiff}");
        let loose = |c: f64| run.play(Kelvin::from_celsius(c).unwrap()).value().to_degrees();
        assert!(loose(-13.0) == 0.0 && (loose(-40.0) - 1.88).abs() < 0.01, "{}", loose(-40.0));
        // The cable that pulls it up gone, it can still be pulled down, and not up.
        let mut run = new();
        run.parted[0] = true;
        assert!(held(&mut run, 5.0, warm).0 == 0.0 && held(&mut run, -5.0, warm).0 > 60.0);
    }
}
