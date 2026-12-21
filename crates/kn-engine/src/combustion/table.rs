//! The cycle's angle table: the tabulated crank angles at which a cylinder's cycle is integrated, with each angle's
//! volume, wall area and motored-pressure ratio, so an event needs no trigonometry (`machines-engines.md` §1;
//! `prevalidate-machines.md` §2.1: at least 24 compression points, graded toward TDC, because 16 read the
//! compression temperature 13 K low at −20 °C).
//!
//! Angles are from the cylinder's firing TDC. The closed part runs from intake-valve close (IVC) to exhaust-valve open
//! (EVO): [`COMPRESSION`] steps graded toward TDC as `θ = θ_IVC (1 − u)^1.5`, then [`EXPANSION`] steps graded away
//! from it as `θ = θ_EVO u^1.5`. The gas-exchange part runs on to the next IVC in [`EXCHANGE`] steps: blowdown to BDC,
//! then (four-stroke) the exhaust and intake strokes.

use core::f64::consts::PI;

use kn_math::det;

use crate::spec::{Cycle, Geometry};

/// Compression steps from IVC to TDC.
pub const COMPRESSION: usize = 28;
/// Expansion steps from TDC to EVO.
pub const EXPANSION: usize = 36;
/// Gas-exchange steps from EVO to the next IVC.
pub const EXCHANGE: usize = 14;
/// The index of TDC.
pub const TDC: usize = COMPRESSION;
/// The index of EVO.
pub const EVO: usize = COMPRESSION + EXPANSION;
/// Points in a whole cycle's table, both ends included.
pub const POINTS: usize = EVO + EXCHANGE + 1;
/// The polytropic exponent of the motored reference pressure (Woschni's `p_mot`).
const MOTORED_EXPONENT: f64 = 1.35;

/// Valve or port timing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timing {
    /// Intake close after BDC, rad.
    pub ivc_after_bdc: f64,
    /// Exhaust open before BDC, rad.
    pub evo_before_bdc: f64,
}

impl Timing {
    /// A typical four-stroke's: IVC 30° after BDC, EVO 40° before (Heywood 2018, §5.4 and Fig. 5.5's ranges).
    #[must_use]
    pub const fn four_stroke() -> Self {
        Self { ivc_after_bdc: 30.0 * PI / 180.0, evo_before_bdc: 40.0 * PI / 180.0 }
    }

    /// A loop-scavenged two-stroke's ports: closing 65° after BDC, exhaust opening 80° before (Heywood 2018, §6.6).
    #[must_use]
    pub const fn two_stroke() -> Self {
        Self { ivc_after_bdc: 65.0 * PI / 180.0, evo_before_bdc: 80.0 * PI / 180.0 }
    }
}

/// One engine's table, shared by its cylinders.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Table {
    /// Angle from firing TDC, rad, rising from IVC to the next IVC (`θ_IVC + cycle`).
    pub theta: Vec<f64>,
    /// Cylinder volume, m³.
    pub volume: Vec<f64>,
    /// Wetted wall area, m².
    pub area: Vec<f64>,
    /// `(V_IVC / V)^1.35`, the motored pressure over its IVC value.
    pub motored: Vec<f64>,
    /// The cycle's length, rad.
    pub period: f64,
}

impl Table {
    /// The table for `geometry` at `timing`.
    #[must_use]
    pub fn new(geometry: &Geometry, timing: Timing) -> Self {
        let ivc = -PI + timing.ivc_after_bdc;
        let evo = PI - timing.evo_before_bdc;
        let period = geometry.cycle.angle();
        let frac =
            |i: usize, n: usize| f64::from(u32::try_from(i).unwrap_or(0)) / f64::from(u32::try_from(n).unwrap_or(1));
        let mut theta = Vec::with_capacity(POINTS);
        for i in 0..COMPRESSION {
            theta.push(ivc * det::pow(1.0 - frac(i, COMPRESSION), 1.5));
        }
        for i in 0..=EXPANSION {
            theta.push(evo * det::pow(frac(i, EXPANSION), 1.5));
        }
        // Gas exchange: 2 steps of blowdown to BDC, then the rest evenly to the next IVC.
        let next_ivc = ivc + period;
        for i in 1..=2 {
            theta.push(evo + (PI - evo) * frac(i, 2));
        }
        let rest = EXCHANGE - 2;
        match geometry.cycle {
            // Six steps of exhaust stroke to TDC, six of intake stroke on to IVC, so TDC is a point.
            Cycle::FourStroke => {
                let half = rest / 2;
                for i in 1..=half {
                    theta.push(PI + PI * frac(i, half));
                }
                for i in 1..=rest - half {
                    theta.push(2.0 * PI + (next_ivc - 2.0 * PI) * frac(i, rest - half));
                }
            }
            Cycle::TwoStroke => {
                for i in 1..=rest {
                    theta.push(PI + (next_ivc - PI) * frac(i, rest));
                }
            }
        }
        let volume: Vec<f64> = theta.iter().map(|&t| geometry.volume(t)).collect();
        let area = theta.iter().map(|&t| geometry.wall_area(t)).collect();
        let v0 = volume.first().copied().unwrap_or(1.0);
        let motored = volume.iter().map(|&v| det::pow(v0 / v, MOTORED_EXPONENT)).collect();
        Self { theta, volume, area, motored, period }
    }

    /// Angle of IVC from firing TDC, rad.
    #[must_use]
    pub fn ivc(&self) -> f64 {
        self.theta.first().copied().unwrap_or(-PI)
    }

    /// The four-stroke's exhaust stroke ends at TDC (`2π` after firing TDC) and its intake stroke runs on to IVC; a
    /// two-stroke scavenges at the intake pressure from BDC.
    #[must_use]
    pub fn exhaust_until(&self, cycle: Cycle) -> f64 {
        match cycle {
            Cycle::FourStroke => 2.0 * PI,
            Cycle::TwoStroke => PI,
        }
    }
}
