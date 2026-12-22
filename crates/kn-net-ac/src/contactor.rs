//! A three-pole contactor (IEC 60947-4-1), with a thermal overload relay where it starts a motor.
//!
//! Its poles open and close on command, each on its own, so a lost phase (a blown fuse, a burnt pole) is a pole left
//! open. Its overload relay is an inverse-time thermal law per pole (`kn-net-protection`) whose trip opens every pole.
//! [`CLASS_10`] sits inside IEC 60947-4-1's limits for trip class 10, read from the standard's Table 2 and Table 3
//! as makers reprint them (Siemens, *Overload relays*, ch. 3, has the 1.05, the 1.2 and the 4 to 10 s): no trip within 2 h at 1.05 `I_r` from cold, a trip within 2 h at
//! 1.2 `I_r`, within 4 min at 1.5 `I_r`, and between 4 and 10 s at 7.2 `I_r`. With `k` = 1.12 and `τ` = 286 s it trips
//! at 1.2 `I_r` in 586 s, at 1.5 in 233 s and at 7.2 in 7.0 s.

use kn_math::Complex;
use kn_units::{Amps, Ohms, Seconds};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_net_protection::InverseTime;

/// A class 10 motor overload relay's thermal law (see the module's notes; fitted inside the standard's limits).
pub const CLASS_10: InverseTime = InverseTime { exponent: 2.0, k: 1.12, tau: Seconds::new(286.0) };

/// A motor overload relay: its setting and its poles' heat.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Overload {
    setting: Amps,
    law: InverseTime,
    theta: [f64; 3],
    tripped: Option<Seconds>,
}

/// A contactor. Terminals: line A, B, C, then load a, b, c.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Contactor {
    terminals: [Node; 6],
    /// Whether each pole is closed.
    poles: [bool; 3],
    contact: Ohms,
    relay: Option<Overload>,
    currents: [Complex; 3],
    time: Seconds,
}

impl Contactor {
    /// A contactor, open.
    #[must_use]
    pub fn new(terminals: [Node; 6]) -> Self {
        Self {
            terminals,
            poles: [false; 3],
            contact: Ohms::new(1e-4),
            relay: None,
            currents: [Complex::ZERO; 3],
            time: Seconds::ZERO,
        }
    }

    /// The same with an overload relay set to `setting` (the motor's full-load current) on `law`.
    #[must_use]
    pub fn with_overload(mut self, setting: Amps, law: InverseTime) -> Self {
        self.relay = Some(Overload { setting, law, theta: [0.0; 3], tripped: None });
        self
    }

    /// Takes its overload relay away: what it feeds is on its own.
    pub fn remove_overload(&mut self) {
        self.relay = None;
    }

    /// Closes every pole (no effect once its relay has tripped, until it is reset).
    pub fn close(&mut self) {
        if !self.tripped() {
            self.poles = [true; 3];
        }
    }

    /// Opens every pole.
    pub fn open(&mut self) {
        self.poles = [false; 3];
    }

    /// Opens or closes one pole (0 to 2): a lost phase.
    pub fn set_pole(&mut self, pole: usize, closed: bool) {
        if let Some(p) = self.poles.get_mut(pole) {
            *p = closed && !self.relay.as_ref().is_some_and(|r| r.tripped.is_some());
        }
    }

    /// Resets its relay (its poles' heat stays).
    pub fn reset(&mut self) {
        if let Some(r) = &mut self.relay {
            r.tripped = None;
        }
    }

    /// Whether every pole is closed.
    #[must_use]
    pub fn closed(&self) -> bool {
        self.poles.iter().all(|&p| p)
    }

    /// Whether its overload relay has tripped.
    #[must_use]
    pub fn tripped(&self) -> bool {
        self.relay.as_ref().is_some_and(|r| r.tripped.is_some())
    }

    /// When its relay tripped, counted from its first step.
    #[must_use]
    pub fn trip_time(&self) -> Option<Seconds> {
        self.relay.as_ref().and_then(|r| r.tripped)
    }

    /// Its relay's hottest pole's heat as a fraction of its trip, 0 to 1 (0 without a relay).
    #[must_use]
    pub fn heat(&self) -> f64 {
        self.relay.as_ref().map_or(0.0, |r| r.theta.iter().fold(0.0, |a, &t| kn_math::det::max(a, t)) / r.law.limit())
    }

    /// The current in each pole (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Each pole's current phasor, from line to load.
    #[must_use]
    pub const fn phasors(&self) -> [Complex; 3] {
        self.currents
    }

    fn admittance(&self, pole: usize) -> Complex {
        if self.poles.get(pole).copied().unwrap_or(false) {
            Complex::real(1.0 / self.contact.value())
        } else {
            Complex::ZERO
        }
    }
}

impl Element<Complex> for Contactor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        for k in 0..3 {
            let y = self.admittance(k);
            between(flows, jac, 6, (k, k + 3), (at(v, k) - at(v, k + 3)) * y, y);
        }
    }

    // Exact latency: its stamp reads its poles alone.
    fn stamp_key(&self) -> Option<u64> {
        Some(self.poles.iter().enumerate().fold(0, |key, (k, &p)| key | (u64::from(p) << k)))
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        self.time = Seconds::new(self.time.value() + ctx.dt.value());
        for k in 0..3 {
            let i = (at(v, k) - at(v, k + 3)) * self.admittance(k);
            if let Some(c) = self.currents.get_mut(k) {
                *c = i;
            }
        }
        let currents = self.currents;
        let Some(relay) = &mut self.relay else { return };
        let mut trip = false;
        for (theta, i) in relay.theta.iter_mut().zip(currents) {
            trip |= relay.law.step(theta, i.abs() / relay.setting.value(), ctx.dt);
        }
        if trip && relay.tripped.is_none() {
            relay.tripped = Some(self.time);
            self.poles = [false; 3];
        }
    }
}
