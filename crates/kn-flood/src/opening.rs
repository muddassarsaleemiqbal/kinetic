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
//! With water over the sill on both sides, but its top still clear, the weir is drowned: it passes the free weir's flow times
//! `(1 − (h₂ / h₁)^{3/2})^{0.385}`, `h₂` and `h₁` the two sides' heights over the sill (J. R. Villemonte, "Submerged-weir discharge
//! studies", *Engineering News-Record* 139, 1947).
//!
//! An opening is upright, a rectangle of its area over its height; a round breach takes its diameter for both. One that
//! lies flat, a hatch in a deck or a hole in a bottom, takes shallow water over its whole rim as a weir, and past
//! `1.5 A / P`, where the two laws meet, as an orifice (as street grates are rated: FHWA HEC-22, *Urban Drainage Design Manual*, 2009,
//! §4.4). Between upright and flat its rim opens with the square of its lean.

use kn_math::{DQuat, DVec3, det};
use kn_units::{CubicMetersPerSecond, Meters, MetersPerSecondSquared, SquareMeters};

/// The discharge coefficient of a sharp-edged breach or hatch (Ruponen 2007).
pub const SHARP: f64 = 0.62;
/// Villemonte's exponent.
const VILLEMONTE: f64 = 0.385;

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
    /// The way it looks out, the hull's body axes; none for one that stands upright however the hull trims.
    #[serde(default)]
    pub facing: Option<DVec3>,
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
            facing: None,
        }
    }

    /// The same looking out `facing`, the hull's body axes: along `y` it lies flat.
    #[must_use]
    pub fn facing(mut self, facing: DVec3) -> Self {
        self.facing = facing.try_normalize();
        self
    }

    /// Where it is at the pose `(position, rotation)`.
    #[must_use]
    pub fn place(&self, (position, rotation): (DVec3, DQuat)) -> Placed {
        let centre = (position + rotation * self.centre).y;
        let area = self.area.value();
        let tall = self.height.value();
        let lean = self.facing.map_or(0.0, |n| (rotation * n).y);
        let flat = (lean * lean).min(1.0);
        let half = 0.5 * tall * det::sqrt(1.0 - flat);
        let across = if tall > 0.0 { area / tall } else { 0.0 };
        let rim = 2.0 * (across + tall);
        let width = across + (rim - across) * flat;
        Placed {
            sill: centre - half,
            centre,
            top: centre + half,
            brim: centre + half + if rim > 0.0 { flat * 1.5 * area / rim } else { 0.0 },
            area,
            width,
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
    /// The height the water over its sill reaches before it takes it as an orifice: its top, or over one lying flat
    /// `1.5 A / P`.
    pub brim: f64,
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
    /// A weir: the height over the sill, `(2/3) C_d b √(2g)`, drowned as far as the low side stands over the sill, and
    /// whether it is.
    Weir { over: f64, coefficient: f64, drowned: bool },
    /// An orifice: the head, `C_d A √(2g)`, and whether the low side is below the centre (the jet falls free).
    Orifice { head: f64, coefficient: f64, free: bool },
}

impl Placed {
    /// The regime between surfaces at `high` and `low` under `g`.
    pub(crate) fn regime(&self, high: f64, low: f64, g: f64) -> Regime {
        let root = det::sqrt(2.0 * g);
        if high <= self.sill {
            Regime::Dry
        } else if high < self.brim {
            let over = high - self.sill;
            // A low side a nanometre short of the sill has reached it.
            let drowned = low > self.sill - 1e-9;
            let share = ((low - self.sill) / over).clamp(0.0, 1.0);
            let passes = det::pow(1.0 - share * det::sqrt(share), VILLEMONTE);
            Regime::Weir { over, coefficient: 2.0 / 3.0 * self.coefficient * self.width * root * passes, drowned }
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
            Regime::Weir { over, coefficient, .. } => coefficient * over * det::sqrt(over),
            Regime::Orifice { head, coefficient, .. } => coefficient * det::sqrt(head),
        };
        CubicMetersPerSecond::new(sign * q)
    }
}
