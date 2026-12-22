//! A parking pawl (`machines-drivetrain.md` §4.2): a pawl on the gearbox housing that drops into a notch of a gear on
//! the output shaft and holds it, up to its tooth's strength.
//!
//! Selected, the pawl rides on the gear's teeth and drops into the next notch the shaft turns to, but only slowly
//! enough: faster than `engage`, the gear's teeth throw it back out each time and it ratchets over them (a spring-
//! loaded pawl's cam and the gear's chamfers are built for this; Naunheimer et al., *Automotive Transmissions*, 2nd
//! ed. 2011, on parking locks; SAE J2208's lock speed, about 5 km/h for a passenger car). In its notch it is a rigid
//! row holding the shaft still, up to `strength`, past which its tooth gives (`RowKind::Bounded`). Deselected, it
//! lifts out, unless the parked load pinches it: a car left on its pawl on a hill rubs the notch's flank on it with
//! `μ` of the load, and the selector can draw it out only under the load `with_release` gives. It stays in until the
//! brakes take the weight, as a driver who parks on a hill finds.

use core::f64::consts::{PI, TAU};

use kn_units::{NewtonMeters, RadiansPerSecond};

use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A parking pawl on a shaft.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ParkingPawl {
    shaft: Shaft,
    row: RowId,
    notches: f64,
    engage: f64,
    strength: f64,
    /// The load it can be drawn out under, N·m.
    release: f64,
    selected: bool,
    locked: bool,
    /// The shaft's (wrapped) angle at the last step's start, and how far it has turned since the pawl was made.
    last: Option<f64>,
    turned: f64,
    ratchets: u64,
    torque: f64,
}

impl ParkingPawl {
    /// A pawl on `shaft` whose gear has `notches` notches, dropping in below `engage` and holding up to `strength`.
    pub fn new(
        line: &mut Driveline,
        shaft: Shaft,
        notches: u32,
        engage: RadiansPerSecond,
        strength: NewtonMeters,
    ) -> Self {
        let row = line.row((shaft, 1.0), None, RowKind::OPEN);
        Self {
            shaft,
            row,
            notches: f64::from(notches.max(1)),
            engage: engage.value().abs(),
            strength: strength.value().abs(),
            release: f64::INFINITY,
            selected: false,
            locked: false,
            last: None,
            turned: 0.0,
            ratchets: 0,
            torque: 0.0,
        }
    }

    /// It can be drawn out of its notch only under this much load.
    #[must_use]
    pub const fn with_release(mut self, release: NewtonMeters) -> Self {
        self.release = release.value().abs();
        self
    }

    /// Selects (park) or deselects it; deselected it lifts out of its notch as soon as its load lets it.
    pub fn select(&mut self, on: bool) {
        self.selected = on;
        self.let_go();
    }

    /// Lifts it out if it is deselected and its load lets it.
    fn let_go(&mut self) {
        if !self.selected && self.torque.abs() <= self.release {
            self.locked = false;
        }
    }

    /// Whether it is in a notch.
    #[must_use]
    pub const fn locked(&self) -> bool {
        self.locked
    }

    /// How many notches it has ratcheted over, too fast to drop in.
    #[must_use]
    pub const fn ratchets(&self) -> u64 {
        self.ratchets
    }

    /// The torque it held the shaft with over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }
}

impl Part for ParkingPawl {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let (angle, rate) = (motion.angle(self.shaft), motion.rate(self.shaft));
        // The hinge's angle wraps; the shaft turns less than half a turn a step.
        let before = self.turned;
        if let Some(last) = self.last {
            let d = angle - last;
            self.turned += if d > PI {
                d - TAU
            } else if d < -PI {
                d + TAU
            } else {
                d
            };
        }
        self.last = Some(angle);
        if self.selected && !self.locked {
            // A notch passed under the pawl since the last step: it drops in if slow enough, else it is thrown out.
            let pitch = TAU / self.notches;
            if (before / pitch).floor() != (self.turned / pitch).floor() {
                if rate.abs() <= self.engage {
                    self.locked = true;
                } else {
                    self.ratchets += 1;
                }
            }
        }
        plan.set(self.row, if self.locked { RowKind::friction(self.strength) } else { RowKind::OPEN });
    }

    fn settle(&mut self, _: &Motion<'_>, solved: &Solved<'_>) {
        self.torque = solved.force(self.row);
        self.let_go();
    }
}
