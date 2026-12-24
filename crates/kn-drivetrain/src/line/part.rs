//! What a part of a driveline sees and does each step: the shafts' motion before the solve, the rows and shaft
//! torques it sets, and the solved forces after.

use super::row::{Coupling, CouplingId, Row, RowId, RowKind, Shaft};
use super::save::PartSave;

/// A part of a driveline (a clutch, a converter, a gearbox): it owns rows and couplings it made on the driveline, sets
/// them and its shafts' torques before each step, and reads what the solver did with them after.
pub trait Part: core::any::Any + Send + Sync + PartSave {
    /// Before the step: sets its rows' kinds and adds its torques, from the shafts' motion at the step's start.
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>);

    /// After the step: reads its rows' and couplings' forces and the shafts' motion at the step's end.
    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let _ = (motion, solved);
    }

    /// The heat it has made since it was built, J (slip, oil shear, a converter's losses).
    fn heat(&self) -> f64 {
        0.0
    }
}

/// The shafts' angles and rates, by shaft index.
#[derive(Clone, Copy, Debug)]
pub struct Motion<'a> {
    pub(crate) angle: &'a [f64],
    pub(crate) rate: &'a [f64],
    pub(crate) step: f64,
    /// The fastest shaft's speed, rad/s, worked out once when the motion is made: every part asks for it, and
    /// each asking used to scan every shaft in the driveline.
    pub(crate) fastest: f64,
}

impl Motion<'_> {
    /// A shaft's angle, rad (0 for a shaft the solver does not have).
    #[must_use]
    pub fn angle(&self, shaft: Shaft) -> f64 {
        self.angle.get(shaft.0).copied().unwrap_or(0.0)
    }

    /// A shaft's rate, rad/s (0 for a shaft the solver does not have).
    #[must_use]
    pub fn rate(&self, shaft: Shaft) -> f64 {
        self.rate.get(shaft.0).copied().unwrap_or(0.0)
    }

    /// The step, s.
    #[must_use]
    pub const fn step(&self) -> f64 {
        self.step
    }

    /// The fastest shaft's speed, rad/s: the scale of the solver's rounding in the rates it solves together.
    #[must_use]
    pub const fn fastest(&self) -> f64 {
        self.fastest
    }
}

/// A shaft's drive for a step: a torque that falls straight with its rate, `τ = effort − damping ω`, solved
/// implicitly by the solver (`kn-physics` `Drive::Torque`).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ShaftDrive {
    /// The torque at zero rate, N·m.
    pub effort: f64,
    /// The fall per unit rate, N·m·s/rad, never negative.
    pub damping: f64,
}

/// What the parts set before a step: their rows' kinds and their shafts' drives.
#[derive(Debug)]
pub struct Plan<'a> {
    pub(crate) rows: &'a mut [Row],
    pub(crate) drives: &'a mut [ShaftDrive],
}

impl Plan<'_> {
    /// Sets a row's kind; a row not in the driveline is ignored.
    pub fn set(&mut self, row: RowId, kind: RowKind) {
        if let Some(r) = self.rows.get_mut(row.0)
            && r.kind != kind
        {
            r.kind = kind;
            r.changed = true;
        }
    }

    /// Sets a row's ratios (its first term's and its second's), for a ratio that changes with the motion (a Hooke
    /// joint, a CVT's belt); a row not in the driveline is ignored.
    pub fn set_ratios(&mut self, row: RowId, first: f64, second: f64) {
        if let Some(r) = self.rows.get_mut(row.0) {
            let now = (r.first.1, r.second.map(|s| s.1));
            let want = (first, r.second.map(|_| second));
            if now != want {
                r.first.1 = first;
                if let Some(s) = &mut r.second {
                    s.1 = second;
                }
                r.moved = true;
            }
        }
    }

    /// A row's kind as it stands.
    #[must_use]
    pub fn kind(&self, row: RowId) -> Option<RowKind> {
        self.rows.get(row.0).map(|r| r.kind)
    }

    /// A row's force over the last step, N·m (0 for a row not in the driveline).
    #[must_use]
    pub fn force(&self, row: RowId) -> f64 {
        self.rows.get(row.0).map_or(0.0, |r| r.force)
    }

    /// Adds a torque `effort − damping ω` to a shaft this step; a negative damping is taken as none.
    pub fn drive(&mut self, shaft: Shaft, effort: f64, damping: f64) {
        if let Some(d) = self.drives.get_mut(shaft.0) {
            d.effort += effort;
            d.damping += if damping > 0.0 { damping } else { 0.0 };
        }
    }
}

/// What the solver did over a step: each row's and coupling's force, and each row's rate and position.
#[derive(Clone, Copy, Debug)]
pub struct Solved<'a> {
    pub(crate) rows: &'a [Row],
    pub(crate) couplings: &'a [Coupling],
    pub(crate) drives: &'a [ShaftDrive],
}

impl Solved<'_> {
    /// A row's force over the step, N·m (0 for a row not in the driveline).
    #[must_use]
    pub fn force(&self, row: RowId) -> f64 {
        self.rows.get(row.0).map_or(0.0, |r| r.force)
    }

    /// A row's rate at the step's end, rad/s.
    #[must_use]
    pub fn rate(&self, row: RowId) -> f64 {
        self.rows.get(row.0).map_or(0.0, |r| r.rate)
    }

    /// A row's position at the step's end, where it holds one.
    #[must_use]
    pub fn position(&self, row: RowId) -> Option<f64> {
        self.rows.get(row.0).and_then(|r| r.position)
    }

    /// A row's kind over the step.
    #[must_use]
    pub fn kind(&self, row: RowId) -> Option<RowKind> {
        self.rows.get(row.0).map(|r| r.kind)
    }

    /// A coupling's force over the step (the torque on its term `k` is `ratioₖ` times it), N·m.
    #[must_use]
    pub fn coupling(&self, coupling: CouplingId) -> f64 {
        self.couplings.get(coupling.0).map_or(0.0, |c| c.force)
    }

    /// A shaft's drive over the step, as the parts and the driveline's own torques summed it.
    #[must_use]
    pub fn drive(&self, shaft: Shaft) -> ShaftDrive {
        self.drives.get(shaft.0).copied().unwrap_or_default()
    }
}
