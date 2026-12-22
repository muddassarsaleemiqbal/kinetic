//! A fuse: its element heats by its time-current law and opens when it melts.

use kn_units::{Amps, Ohms, Seconds};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};
use kn_net_protection::{BLADE_FUSE, GG_FUSE, InverseTime};

/// A fuse.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Fuse {
    terminals: [Node; 2],
    rating: Amps,
    resistance: Ohms,
    law: InverseTime,
    theta: f64,
    blown: bool,
    current: Amps,
    /// Time since the current last rose past its law's operating multiple.
    over: Seconds,
    blew_after: Option<Seconds>,
    /// The step its law's decay was found for, and the decay ([`InverseTime::decay`]): an `exp` a step otherwise.
    decay: (Seconds, f64),
}

impl Fuse {
    /// An automotive blade fuse of `rating` (ISO 8820-3): about 75 mV dropped at its rating.
    #[must_use]
    pub fn blade(a: Node, b: Node, rating: Amps) -> Self {
        Self {
            terminals: [a, b],
            rating,
            resistance: Ohms::new(0.075 / rating.value()),
            law: BLADE_FUSE,
            theta: 0.0,
            blown: false,
            current: Amps::ZERO,
            over: Seconds::ZERO,
            blew_after: None,
            decay: (Seconds::ZERO, 1.0),
        }
    }

    /// An industrial gG cartridge fuse of `rating` (IEC 60269-1, 16 to 100 A): about 80 mV dropped at its rating.
    #[must_use]
    pub fn cartridge(a: Node, b: Node, rating: Amps) -> Self {
        Self { resistance: Ohms::new(0.08 / rating.value()), law: GG_FUSE, ..Self::blade(a, b, rating) }
    }

    /// Its rating.
    #[must_use]
    pub fn rating(&self) -> Amps {
        self.rating
    }

    /// Its law.
    #[must_use]
    pub fn law(&self) -> InverseTime {
        self.law
    }

    /// Whether it has blown.
    #[must_use]
    pub fn blown(&self) -> bool {
        self.blown
    }

    /// How far its element is toward melting, 0 to 1.
    #[must_use]
    pub fn heat(&self) -> f64 {
        kn_math::det::min(self.theta / self.law.limit(), 1.0)
    }

    /// The current through it.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// How long it had carried more than its operating current when it blew.
    #[must_use]
    pub fn blew_after(&self) -> Option<Seconds> {
        self.blew_after
    }

    /// Fits a new fuse of the same rating.
    pub fn replace(&mut self) {
        self.blown = false;
        self.theta = 0.0;
        self.over = Seconds::ZERO;
        self.blew_after = None;
    }

    fn conductance(&self) -> f64 {
        if self.blown { 0.0 } else { 1.0 / self.resistance.value() }
    }
}

impl Element<f64> for Fuse {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.conductance();
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1)), g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        if self.blown {
            self.current = Amps::ZERO;
            return;
        }
        let dv = at(v, 0) - at(v, 1);
        if dv == 0.0 && self.theta == 0.0 {
            self.current = Amps::ZERO;
            self.over = Seconds::ZERO;
            return;
        }
        self.current = Amps::new(self.conductance() * dv);
        let multiple = self.current / self.rating;
        self.over = if multiple.abs() > self.law.k { self.over + ctx.dt } else { Seconds::ZERO };
        if self.decay.0 != ctx.dt {
            self.decay = (ctx.dt, self.law.decay(ctx.dt));
        }
        if self.law.advance(&mut self.theta, multiple, self.decay.1) {
            self.blown = true;
            self.blew_after = Some(self.over);
        }
    }
}
