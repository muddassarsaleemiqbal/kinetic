//! A breach, door or hatch, and the flow through it (§6.2).
//!
//! Under water on its high side, an opening passes the orifice flow `Q = C_d A √(2 g ΔH)` on the head between the two
//! free surfaces, the low side's taken no lower than the opening's centre: below that the jet falls free and the head
//! is the depth of the centre (Torricelli). With the high side's surface between its sill and its top and the low
//! side's below the sill, it is a free weir, `Q = (2/3) C_d b √(2g) h^{3/2}` on the height `h` over the sill
//! (Henderson, *Open Channel Flow*, 1966). Ruponen's flooding simulations take `C_d ≈ 0.62` for sharp breaches
//! and hatches (P. Ruponen, *Progressive Flooding of a Damaged Passenger Ship*, Helsinki University of Technology,
//! 2007).
//!
//! An opening is upright, a rectangle of its area over its height; a round breach takes its diameter for both. A
//! partly exposed opening with water above its sill on both sides is taken as a whole orifice: the drowned weir is
//! not modelled.

use kn_math::{DQuat, DVec3, det};
use kn_units::{CubicMetersPerSecond, Meters, MetersPerSecondSquared, SquareMeters};

/// The discharge coefficient of a sharp-edged breach or hatch (Ruponen 2007).
pub const SHARP: f64 = 0.62;

/// One side of an opening.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Room {
    /// The sea outside the hull.
    Sea,
    /// A compartment, by its index in the hull's list.
    Compartment(usize),
}

/// An opening between two rooms.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Opening {
    /// Its centre, the hull's body axes.
    pub centre: DVec3,
    /// Its open area.
    pub area: SquareMeters,
    /// Its height, sill to top.
    pub height: Meters,
    /// Its discharge coefficient.
    pub coefficient: f64,
    /// The rooms it joins.
    pub between: [Room; 2],
}

impl Opening {
    /// A round sharp-edged breach of `diameter` centred at `centre`.
    #[must_use]
    pub fn round(centre: DVec3, diameter: Meters, between: [Room; 2]) -> Self {
        let d = diameter.value();
        Self {
            centre,
            area: SquareMeters::new(core::f64::consts::FRAC_PI_4 * d * d),
            height: diameter,
            coefficient: SHARP,
            between,
        }
    }

    /// Where it is at the pose `(position, rotation)`.
    #[must_use]
    pub fn place(&self, (position, rotation): (DVec3, DQuat)) -> Placed {
        let centre = (position + rotation * self.centre).y;
        let half = 0.5 * self.height.value();
        let area = self.area.value();
        Placed {
            sill: centre - half,
            centre,
            top: centre + half,
            area,
            width: if half > 0.0 { area / (2.0 * half) } else { 0.0 },
            coefficient: self.coefficient,
        }
    }
}

/// An opening placed in the world: its heights (m), area (m²), width (m) and discharge coefficient.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    /// Its sill's height.
    pub sill: f64,
    /// Its centre's height.
    pub centre: f64,
    /// Its top's height.
    pub top: f64,
    /// Its open area.
    pub area: f64,
    /// Its width, area over height.
    pub width: f64,
    /// Its discharge coefficient.
    pub coefficient: f64,
}

/// How water passes a placed opening between surfaces at `high` and `low` (m), `low ≤ high`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Regime {
    /// The high side's surface is at or below the sill.
    Dry,
    /// A free weir: the height over the sill, and `(2/3) C_d b √(2g)`.
    Weir { over: f64, coefficient: f64 },
    /// An orifice: the head, `C_d A √(2g)`, and whether the low side is below the centre (the jet falls free).
    Orifice { head: f64, coefficient: f64, free: bool },
}

impl Placed {
    /// The regime between surfaces at `high` and `low` under `g`.
    pub(crate) fn regime(&self, high: f64, low: f64, g: f64) -> Regime {
        let root = det::sqrt(2.0 * g);
        if high <= self.sill {
            Regime::Dry
        } else if high < self.top && low <= self.sill {
            Regime::Weir { over: high - self.sill, coefficient: 2.0 / 3.0 * self.coefficient * self.width * root }
        } else {
            let free = low < self.centre;
            Regime::Orifice {
                head: (high - low.max(self.centre)).max(0.0),
                coefficient: self.coefficient * self.area * root,
                free,
            }
        }
    }

    /// The flow from the side whose surface is at `high` to the side at `low`, at this instant.
    #[must_use]
    pub fn flow(&self, high: Meters, low: Meters, gravity: MetersPerSecondSquared) -> CubicMetersPerSecond {
        let (high, low) = (high.value(), low.value());
        let sign = if high >= low { 1.0 } else { -1.0 };
        let q = match self.regime(high.max(low), high.min(low), gravity.value()) {
            Regime::Dry => 0.0,
            Regime::Weir { over, coefficient } => coefficient * over * det::sqrt(over),
            Regime::Orifice { head, coefficient, .. } => coefficient * det::sqrt(head),
        };
        CubicMetersPerSecond::new(sign * q)
    }
}
