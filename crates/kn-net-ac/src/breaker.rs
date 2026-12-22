//! A three-pole moulded-case circuit breaker (IEC 60947-2) with a thermal (long-time) and an instantaneous
//! (magnetic) release: any pole's release opens all three.
//!
//! IEC 60947-2 sets no fixed trip curve, only bounds: the long-time release must not trip at 1.05 times its setting
//! and must trip at 1.30 times within the conventional time (2 h above 63 A), and the instantaneous release must
//! trip at 120 % of its setting and not at 80 % (section 8.3.3). This model's thermal law is
//! [`MCCB_THERMAL`] (`k` = 1.17 between the two, `τ` = 200 s) and its instantaneous release trips at its setting,
//! which a thermal-magnetic MCCB makes adjustable over about 5 to 10 times its rating. (IEC 60898-1's B, C and D
//! curves are for miniature breakers up to 125 A, not these.) A miniature breaker ([`Breaker::miniature`],
//! IEC 60898-1) has [`MCB_THERMAL`] and its curve's magnetic release ([`Curve::magnetic`]).

use kn_math::Complex;
use kn_units::{Amps, Ohms, Seconds};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_net_protection::{Curve, InverseTime, MCB_THERMAL, MCCB_THERMAL};

/// What opened a breaker.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Trip {
    /// The thermal (overload) release.
    Thermal,
    /// The magnetic (short-circuit) release.
    Magnetic,
}

/// A breaker. Terminals: line A, B, C, then load a, b, c.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Breaker {
    terminals: [Node; 6],
    rating: Amps,
    instantaneous: Amps,
    law: InverseTime,
    contact: Ohms,
    closed: bool,
    theta: [f64; 3],
    currents: [Complex; 3],
    over: Seconds,
    trip: Option<(Trip, Seconds)>,
}

impl Breaker {
    /// A moulded-case breaker (IEC 60947-2) of `rating` whose instantaneous release is set to `instantaneous`,
    /// closed.
    #[must_use]
    pub fn moulded_case(terminals: [Node; 6], rating: Amps, instantaneous: Amps) -> Self {
        Self {
            terminals,
            rating,
            instantaneous,
            law: MCCB_THERMAL,
            contact: Ohms::new(5e-5),
            closed: true,
            theta: [0.0; 3],
            currents: [Complex::ZERO; 3],
            over: Seconds::ZERO,
            trip: None,
        }
    }

    /// A miniature breaker (IEC 60898-1) of `rating` and magnetic `curve`, closed: [`MCB_THERMAL`], and a magnetic
    /// release at the middle of the curve's band (a 16 A type B at 64 A).
    #[must_use]
    pub fn miniature(terminals: [Node; 6], rating: Amps, curve: Curve) -> Self {
        let instantaneous = Amps::new(curve.magnetic() * rating.value());
        Self { law: MCB_THERMAL, ..Self::moulded_case(terminals, rating, instantaneous) }
    }

    /// Whether it is closed.
    #[must_use]
    pub fn closed(&self) -> bool {
        self.closed
    }

    /// Opens it by hand.
    pub fn open(&mut self) {
        self.closed = false;
    }

    /// Closes it (resetting a trip); its bimetals keep their heat.
    pub fn close(&mut self) {
        self.closed = true;
        self.trip = None;
        self.over = Seconds::ZERO;
    }

    /// Its rating.
    #[must_use]
    pub fn rating(&self) -> Amps {
        self.rating
    }

    /// Its thermal law.
    #[must_use]
    pub fn law(&self) -> InverseTime {
        self.law
    }

    /// Where its instantaneous (magnetic) release trips.
    #[must_use]
    pub fn magnetic(&self) -> Amps {
        self.instantaneous
    }

    /// Sets where its instantaneous release trips, on its dial or by the maintenance switch some have beside their door.
    pub const fn set_magnetic(&mut self, instantaneous: Amps) {
        self.instantaneous = instantaneous;
    }

    /// What tripped it, and how long the current had been past its thermal pickup when it did.
    #[must_use]
    pub fn trip(&self) -> Option<(Trip, Seconds)> {
        self.trip
    }

    /// The current in each pole (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// The hottest pole's progress toward its thermal trip, 0 to 1.
    #[must_use]
    pub fn heat(&self) -> f64 {
        self.theta.iter().fold(0.0, |a, &t| kn_math::det::max(a, t)) / self.law.limit()
    }

    fn admittance(&self) -> Complex {
        if self.closed { Complex::real(1.0 / self.contact.value()) } else { Complex::ZERO }
    }
}

impl Element<Complex> for Breaker {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = self.admittance();
        for k in 0..3 {
            between(flows, jac, 6, (k, k + 3), (at(v, k) - at(v, k + 3)) * y, y);
        }
    }

    // Exact latency: its stamp reads whether it is closed; its contact is fixed.
    fn stamp_key(&self) -> Option<u64> {
        Some(u64::from(self.closed))
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let y = self.admittance();
        let mut worst = 0.0_f64;
        let mut peak = 0.0_f64;
        let mut thermal = false;
        for k in 0..3 {
            let i = (at(v, k) - at(v, k + 3)) * y;
            let m = i.abs() / self.rating.value();
            worst = kn_math::det::max(worst, m);
            peak = kn_math::det::max(peak, i.abs());
            if let Some(theta) = self.theta.get_mut(k) {
                thermal |= self.law.step(theta, m, ctx.dt);
            }
            if let Some(c) = self.currents.get_mut(k) {
                *c = i;
            }
        }
        if !self.closed {
            return;
        }
        self.over = if worst > self.law.k { self.over + ctx.dt } else { Seconds::ZERO };
        let trip = if peak >= self.instantaneous.value() {
            Some(Trip::Magnetic)
        } else if thermal {
            Some(Trip::Thermal)
        } else {
            None
        };
        if let Some(t) = trip {
            self.closed = false;
            self.trip = Some((t, self.over));
        }
    }
}
