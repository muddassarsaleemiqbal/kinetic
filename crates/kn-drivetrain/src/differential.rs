//! Differentials (`differential`, `machines-drivetrain.md` §5.2): an open bevel differential as one ratio coupling
//! `ω_l + ω_r − 2 ω_c = 0`, splitting the carrier's torque equally whatever the wheels' speeds (Gillespie,
//! *Fundamentals of Vehicle Dynamics*, 1992, ch. 2; Naunheimer et al., *Automotive Transmissions*, 2nd ed. 2011, ch.
//! 7). A planetary one between two axles splits it unevenly by its teeth ([`Differential::planetary`]): its input on the
//! carrier, the ring to the one that has more, the sun to the other, `z_r ω_r + z_s ω_s = (z_r + z_s) ω_c`, so each has its own share of
//! the teeth, `T_r / T_s = z_r / z_s`, whatever their speeds. Either has its bias, one row across the half-shafts `ω_l − ω_r`:
//!
//! - **locked**: a rigid row, the wheels at one speed;
//! - **helical (Torsen)**: a friction row holding the wheels' torque difference to `(TBR − 1) / (TBR + 1) |τ_c|`, so the
//!   slower wheel's torque is at most `TBR` times the faster's, and nothing biases a wheel with no grip, `τ_c` then zero;
//! - **clutch-pack (Salisbury)**: a friction row holding the difference (the locking torque) to
//!   `τ_preload + k_ramp |τ_c|`;
//! - **viscous**: a damper row putting `c (ω_l − ω_r)` on each half-shaft, against the faster one.
//!
//! The capped rows take `|τ_c|` from the last step's coupling, a step late, as a mesh's loss does (`docs/decisions.md`
//! §207).

use kn_units::NewtonMeters;

use crate::line::{CouplingId, Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// How a differential biases its torque.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Bias {
    /// None: 50:50.
    Open,
    /// A helical (Torsen) differential's torque bias ratio, `TBR` (2.5 to 4).
    Helical {
        /// The torque bias ratio.
        tbr: f64,
    },
    /// A clutch-pack limited slip: its preload, N·m, and the ramps' share of the carrier's torque.
    ClutchPack {
        /// The springs' preload.
        preload: NewtonMeters,
        /// `k_ramp`.
        ramp: f64,
    },
    /// A viscous coupling across the half-shafts, N·m·s/rad.
    Viscous {
        /// Its damping.
        damping: f64,
    },
}

/// A differential between a carrier and two half-shafts.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Differential {
    shafts: [Shaft; 3],
    bias: Bias,
    locked: bool,
    coupling: CouplingId,
    /// The coupling's terms on the left and the right shaft.
    terms: [f64; 2],
    row: RowId,
    split: f64,
    across: f64,
}

impl Differential {
    /// A differential on `carrier` driving `left` and `right`, biased by `bias`, unlocked.
    pub fn new(line: &mut Driveline, carrier: Shaft, (left, right): (Shaft, Shaft), bias: Bias) -> Self {
        let coupling = line.couple(&[(left, 1.0), (right, 1.0), (carrier, -2.0)]);
        let row = line.row((left, 1.0), Some((right, -1.0)), RowKind::OPEN);
        Self {
            shafts: [carrier, left, right],
            bias,
            locked: false,
            coupling,
            terms: [1.0; 2],
            row,
            split: 0.0,
            across: 0.0,
        }
    }

    /// A planetary differential, for between two axles: `first` has the share `share` of the carrier's torque, 0 to 1, and `second` the
    /// rest. A helical one's bias is of the carrier's torque, about that split.
    pub fn planetary(
        line: &mut Driveline,
        carrier: Shaft,
        (first, second): (Shaft, Shaft),
        share: f64,
        bias: Bias,
    ) -> Self {
        let share = if share.is_nan() { 0.5 } else { share.clamp(0.0, 1.0) };
        let terms = [2.0 * share, 2.0 * (1.0 - share)];
        let coupling = line.couple(&[(first, terms[0]), (second, terms[1]), (carrier, -2.0)]);
        let row = line.row((first, 1.0), Some((second, -1.0)), RowKind::OPEN);
        Self { shafts: [carrier, first, second], bias, locked: false, coupling, terms, row, split: 0.0, across: 0.0 }
    }

    /// Locks or unlocks it (a locker's dog, air, electric or by cable).
    pub fn set_locked(&mut self, locked: bool) {
        self.locked = locked;
    }

    /// Whether it is locked.
    #[must_use]
    pub const fn locked(&self) -> bool {
        self.locked
    }

    /// The torque it put on its carrier over the last step.
    #[must_use]
    pub fn carrier_torque(&self) -> NewtonMeters {
        NewtonMeters::new(-2.0 * self.split)
    }

    /// The torques it put on its left and right half-shafts over the last step.
    #[must_use]
    pub fn wheel_torques(&self) -> [NewtonMeters; 2] {
        let [left, right] = self.terms.map(|t| t * self.split);
        [NewtonMeters::new(left + self.across), NewtonMeters::new(right - self.across)]
    }

    /// The carrier, left and right shafts.
    #[must_use]
    pub const fn shafts(&self) -> [Shaft; 3] {
        self.shafts
    }
}

impl Part for Differential {
    fn prepare(&mut self, _motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let carrier = 2.0 * self.split.abs();
        let kind = if self.locked {
            RowKind::friction(RIGID)
        } else {
            match self.bias {
                Bias::Open => RowKind::OPEN,
                // The row puts its torque on each half-shaft, one forward and one back, so the wheels' difference is
                // twice its cap.
                Bias::Helical { tbr } => {
                    let tbr = tbr.max(1.0);
                    RowKind::friction(0.5 * (tbr - 1.0) / (tbr + 1.0) * carrier)
                }
                Bias::ClutchPack { preload, ramp } => {
                    RowKind::friction(0.5 * (preload.value().max(0.0) + ramp.max(0.0) * carrier))
                }
                Bias::Viscous { damping } => RowKind::damper(damping.max(0.0)),
            }
        };
        plan.set(self.row, kind);
    }

    fn settle(&mut self, _motion: &Motion<'_>, solved: &Solved<'_>) {
        self.split = solved.coupling(self.coupling);
        self.across = solved.force(self.row);
    }
}
