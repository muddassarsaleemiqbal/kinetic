//! The bead (`tyres.md` §3.2): without beadlocks a tyre unseats when its gauge pressure is below `p_unseat` **and** the
//! lateral load beats the bead seat's friction,
//!
//! ```text
//! F_y > F_bead = k_bead (p_gauge + p_fit) 2a
//! ```
//!
//! with `p_fit ≈ 15 kPa` the interference fit and `k_bead ≈ 0.35 m` (§171: the design writes `k_bead ≈ 0.35` with no
//! unit, and a force from a pressure and a length needs one more length). Unseating opens a 400 mm² gap.
//!
//! The same friction turns the tyre with its rim. Seated, each of the two beads holds `k_bead (p_gauge + p_fit)` newtons
//! on every metre round the rim, so the pair pass a torque of `4π r² k_bead (p_gauge + p_fit)` on a rim of radius `r`:
//! ten times a car's brakes when it is blown up, less than they ask when it is flat. A loose bead passes only what the
//! load presses on it, [`LOOSE`] of it at the rim's radius.
//!
//! Air blown in faster than the gap lets it out pushes the bead home again at [`SEATS`]. An ordinary air line cannot, a blast tank can.

use kn_units::{Meters, NewtonMeters, Newtons, Pascals, SquareMeters};

/// The gap an unseated bead opens.
pub const BEAD_GAP: SquareMeters = SquareMeters::new(400e-6);

/// The gauge pressure that pushes a loose bead home (an estimate: fitters see car and truck beads pop on between some 0.7 and 1.7 bar,
/// and may not go past 2.75).
pub const SEATS: Pascals = Pascals::new(100e3);

/// The friction of a loose bead on its rim: the seat's own 0.35 (`tyres.md` §3.2).
pub const LOOSE: f64 = 0.35;

/// A bead's hold on its rim.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bead {
    /// The gauge pressure below which it may unseat, `p_unseat`.
    pub unseat: Pascals,
    /// The interference fit `p_fit`.
    pub fit: Pascals,
    /// The seat's friction length `k_bead`.
    pub friction: Meters,
}

impl Bead {
    /// A car or light-truck tyre's bead: unseats below 50 kPa.
    pub const CAR: Self = Self::new(50e3);
    /// A truck tyre's bead: below 80 kPa.
    pub const TRUCK: Self = Self::new(80e3);
    /// An agricultural radial's bead: below 35 kPa.
    pub const AGRICULTURAL: Self = Self::new(35e3);
    /// A bead held by beadlocks: below 12 kPa.
    pub const BEADLOCK: Self = Self::new(12e3);

    /// A run-flat tyre's, whose rim has a hump either side of it: it stays on with no air at all.
    pub const RUN_FLAT: Self = Self::new(0.0);

    /// A bead unseating below `unseat` pascals, with the usual fit and friction.
    #[must_use]
    pub const fn new(unseat: f64) -> Self {
        Self { unseat: Pascals::new(unseat), fit: Pascals::new(15e3), friction: Meters::new(0.35) }
    }

    /// The gap a loose bead leaves with the tyre at gauge pressure `gauge`: its own, closing as the air pushes it out toward its seat.
    #[must_use]
    pub fn gap(gauge: Pascals) -> SquareMeters {
        BEAD_GAP * (1.0 - gauge.value() / SEATS.value()).clamp(0.0, 1.0)
    }

    /// The lateral load the seat holds at gauge pressure `gauge` with a patch `half_length` long.
    #[must_use]
    pub fn hold(&self, gauge: Pascals, half_length: Meters) -> Newtons {
        let p = gauge.value().max(0.0) + self.fit.value();
        Newtons::new(self.friction.value() * p * 2.0 * half_length.value().max(0.0))
    }

    /// The torque its rim, of radius `rim`, passes to the tyre before it turns in it: seated at gauge pressure `gauge`, or
    /// with its bead `loose` under `load`.
    #[must_use]
    pub fn torque(&self, gauge: Pascals, rim: Meters, (loose, load): (bool, Newtons)) -> NewtonMeters {
        let r = rim.value();
        NewtonMeters::new(if loose {
            LOOSE * load.value().max(0.0) * r
        } else {
            let p = gauge.value().max(0.0) + self.fit.value();
            4.0 * core::f64::consts::PI * r * r * self.friction.value() * p
        })
    }

    /// Whether the bead unseats under lateral load `lateral` at gauge pressure `gauge`.
    #[must_use]
    pub fn unseats(&self, gauge: Pascals, lateral: Newtons, half_length: Meters) -> bool {
        gauge.value() < self.unseat.value() && lateral.value().abs() > self.hold(gauge, half_length).value()
    }
}
