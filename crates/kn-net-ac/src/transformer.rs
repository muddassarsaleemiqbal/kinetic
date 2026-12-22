//! A three-phase transformer as three single-phase units, in the vector groups of IEC 60076-1 (clause 7 and annex D):
//! - **Dyn11** (the usual distribution transformer): unit `k` has its high-voltage winding between lines `k` and
//!   `k + 1` (delta) and its low-voltage winding from phase `k` to the neutral (star), so the low side leads by 30°.
//! - **Yyn0**: both windings from phase `k` to their side's star point, so the sides are in phase. The high side's star
//!   point is a terminal, left free or earthed; left free, it carries no zero sequence, and with no magnetising branch
//!   (below) neither does the low side: a load from one phase to the neutral then moves the neutral, as it does in a
//!   bank of three single units.
//! - **Yd1**: the high winding from phase `k` to its star point, the low one between phases `k` and `k + 1`, so the low
//!   side lags by 30°.
//!
//! Each unit is an ideal ratio with its short-circuit impedance on the low side, from the rated short-circuit
//! voltage `u_k` and its resistive part `u_R` (IEC 60909-0, equations 7 to 9): `Z = u_k U² / S`, `R = u_R U² / S`,
//! `X = √(Z² − R²)`, three times that in each winding of a low side in delta. The magnetising branch is left out (it draws about 1 % of rated current).
//!
//! A unit between winding 1 (`p₁`, `q₁`) and winding 2 (`p₂`, `q₂`) with ratio `n` and admittance `y` on side 2
//! carries `i = y (v₁/n − v₂)` out of `p₂` and `i/n` into `p₁`: a reciprocal stamp.

use kn_math::Complex;
use kn_units::{Amps, VoltAmperes, Volts};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};

/// How a transformer's windings are joined (IEC 60076-1, clause 7).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum VectorGroup {
    /// Delta to star with its neutral out, the low side 30° ahead.
    Dyn11,
    /// Star to star with its neutral out, in phase.
    Yyn0,
    /// Star to delta, the low side 30° behind.
    Yd1,
}

impl VectorGroup {
    /// Unit `k`'s terminal indices: (p₁, q₁, p₂, q₂), of A, B, C, a, b, c and then the star points (see
    /// [`Transformer`]).
    const fn unit(self, k: usize) -> [usize; 4] {
        match self {
            Self::Dyn11 => [k, (k + 1) % 3, 3 + k, 6],
            Self::Yyn0 => [k, 7, 3 + k, 6],
            Self::Yd1 => [k, 6, 3 + k, 3 + (k + 1) % 3],
        }
    }

    /// How many terminals it brings out.
    const fn terminals(self) -> usize {
        match self {
            Self::Dyn11 | Self::Yd1 => 7,
            Self::Yyn0 => 8,
        }
    }
}

/// A transformer's rating plate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plate {
    /// Its rated power.
    pub rating: VoltAmperes,
    /// Its high side's line voltage.
    pub high: Volts,
    /// Its low side's line voltage.
    pub low: Volts,
    /// Its short-circuit voltage, a fraction of rated.
    pub uk: f64,
    /// That voltage's resistive part.
    pub ur: f64,
    /// The electrical frequency it is rated at, rad/s.
    pub omega: f64,
}

/// A transformer. Terminals: high side A, B, C; low side a, b, c; then Dyn11's low neutral, Yyn0's low neutral and high
/// star point, or Yd1's high star point.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Transformer {
    group: VectorGroup,
    /// Its terminals; a group with seven leaves the last at the reference, unused.
    terminals: [Node; 8],
    ratio: f64,
    resistance: f64,
    /// Leakage inductance on the low side, H, from the reactance at its rated frequency.
    inductance: f64,
    currents: [Complex; 3],
}

impl Transformer {
    /// A Dyn11 transformer rated `rating`, `high` and `low` line voltages, short-circuit voltage `uk` and its
    /// resistive part `ur` (fractions), at the rated electrical frequency `rated_omega` (rad/s).
    #[must_use]
    pub fn dyn11(
        [a, b, c, u, v, w, n]: [Node; 7],
        rating: VoltAmperes,
        high: Volts,
        low: Volts,
        uk: f64,
        ur: f64,
        rated_omega: f64,
    ) -> Self {
        let plate = Plate { rating, high, low, uk, ur, omega: rated_omega };
        Self::of(VectorGroup::Dyn11, [a, b, c, u, v, w, n, Node::REFERENCE], &plate)
    }

    /// A Yyn0 transformer to `plate`: terminals A, B, C, a, b, c, the low neutral and the high star point.
    #[must_use]
    pub fn yyn0(terminals: [Node; 8], plate: &Plate) -> Self {
        Self::of(VectorGroup::Yyn0, terminals, plate)
    }

    /// A Yd1 transformer to `plate`: terminals A, B, C, a, b, c and the high star point.
    #[must_use]
    pub fn yd1([a, b, c, u, v, w, n]: [Node; 7], plate: &Plate) -> Self {
        Self::of(VectorGroup::Yd1, [a, b, c, u, v, w, n, Node::REFERENCE], plate)
    }

    fn of(group: VectorGroup, terminals: [Node; 8], plate: &Plate) -> Self {
        let (high, low) = (plate.high.value(), plate.low.value());
        let z_base = low * low / plate.rating.value();
        let (z, r) = (plate.uk * z_base, plate.ur * z_base);
        let x = libm::sqrt(kn_math::det::max(z * z - r * r, 0.0));
        let root = libm::sqrt(3.0);
        let (ratio, windings) = match group {
            VectorGroup::Dyn11 => (high / (low / root), 1.0),
            VectorGroup::Yyn0 => (high / low, 1.0),
            VectorGroup::Yd1 => (high / root / low, 3.0),
        };
        Self {
            group,
            terminals,
            ratio,
            resistance: windings * r,
            inductance: windings * x / plate.omega,
            currents: [Complex::ZERO; 3],
        }
    }

    fn admittance(&self, ctx: &Ctx) -> Complex {
        Complex::ONE / Complex::new(self.resistance, ctx.omega.value() * self.inductance)
    }

    /// How its windings are joined.
    #[must_use]
    pub fn group(&self) -> VectorGroup {
        self.group
    }

    /// The low side's winding currents (RMS): its phase currents where that side is a star.
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// The low side's winding current phasors (out of a, b, c).
    #[must_use]
    pub fn phasors(&self) -> [Complex; 3] {
        self.currents
    }

    /// The current into each of its high side's terminals (phasor): its windings' over the ratio, and in delta the
    /// difference of the two that meet there.
    #[must_use]
    pub fn high_phasors(&self) -> [Complex; 3] {
        let wound = self.currents.map(|c| c.scale(1.0 / self.ratio));
        let [a, b, c] = wound;
        match self.group {
            VectorGroup::Dyn11 => [a - c, b - a, c - b],
            VectorGroup::Yyn0 | VectorGroup::Yd1 => wound,
        }
    }
}

impl Element<Complex> for Transformer {
    fn terminals(&self) -> &[Node] {
        self.terminals.get(..self.group.terminals()).unwrap_or(&[])
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let (y, inv_n, terminals) = (self.admittance(ctx), 1.0 / self.ratio, self.group.terminals());
        for k in 0..3 {
            let t = self.group.unit(k);
            let [p1, q1, p2, q2] = t;
            let i = y * ((at(v, p1) - at(v, q1)).scale(inv_n) - (at(v, p2) - at(v, q2)));
            // Into the element: i/n at p₁, −i/n at q₁, −i at p₂, +i at q₂.
            let weights = [inv_n, -inv_n, -1.0, 1.0];
            // ∂i/∂v = y · (1/n, −1/n, −1, 1) over (p₁, q₁, p₂, q₂).
            for (r, &wr) in t.iter().zip(&weights) {
                add(flows, *r, i.scale(wr));
                for (c, &wc) in t.iter().zip(&weights) {
                    add(jac, r * terminals + c, y.scale(wr * wc));
                }
            }
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let (y, inv_n) = (self.admittance(ctx), 1.0 / self.ratio);
        for k in 0..3 {
            let [p1, q1, p2, q2] = self.group.unit(k);
            if let Some(c) = self.currents.get_mut(k) {
                *c = y * ((at(v, p1) - at(v, q1)).scale(inv_n) - (at(v, p2) - at(v, q2)));
            }
        }
    }
}
