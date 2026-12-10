//! A three-pole circuit breaker with thermal and magnetic releases (`kn-net-protection`): any pole's release
//! opens all three.

use kn_math::Complex;
use kn_units::{Amps, Ohms, Seconds};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_net_protection::{Curve, InverseTime, MCCB_THERMAL};

/// What opened a breaker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trip {
    /// The thermal (overload) release.
    Thermal,
    /// The magnetic (short-circuit) release.
    Magnetic,
}

/// A breaker. Terminals: line A, B, C, then load a, b, c.
#[derive(Clone, Debug)]
pub struct Breaker {
    terminals: [Node; 6],
    rating: Amps,
    curve: Curve,
    law: InverseTime,
    contact: Ohms,
    closed: bool,
    theta: [f64; 3],
    currents: [Complex; 3],
    over: Seconds,
    trip: Option<(Trip, Seconds)>,
}

impl Breaker {
    /// A moulded-case breaker (IEC 60947-2) of `rating` with a magnetic release in `curve`'s band, closed.
    #[must_use]
    pub fn moulded_case(terminals: [Node; 6], rating: Amps, curve: Curve) -> Self {
        Self {
            terminals,
            rating,
            curve,
            law: MCCB_THERMAL,
            contact: Ohms::new(5e-5),
            closed: true,
            theta: [0.0; 3],
            currents: [Complex::ZERO; 3],
            over: Seconds::ZERO,
            trip: None,
        }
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

    /// Where its magnetic release trips, in amperes.
    #[must_use]
    pub fn magnetic(&self) -> Amps {
        self.rating * self.curve.magnetic()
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

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let y = self.admittance();
        let mut worst = 0.0_f64;
        let mut thermal = false;
        for k in 0..3 {
            let i = (at(v, k) - at(v, k + 3)) * y;
            let m = i.abs() / self.rating.value();
            worst = kn_math::det::max(worst, m);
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
        let trip = if worst >= self.curve.magnetic() {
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
