//! A fuse: its element heats by its time-current law and opens when it melts.
//!
//! A direct current has no zero to go out at, so what opens is an arc, and it goes out only if the fuse's gap can hold its supply's voltage
//! off: a car's blade is made for 32 V (ISO 8820-3) and a cartridge of the kind houses have for 250 (IEC 60269-1). Behind more than that the
//! melted element burns on at about that voltage, and takes its holder with it ([`Fuse::arcing`]): why a battery car's fuses are long tubes of
//! sand.

use kn_units::{Amps, Joules, Ohms, Seconds, Volts};

use kn_net_core::stamp::{at, conductance, line, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};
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
    /// The most volts its gap holds off.
    #[serde(default = "any")]
    pub holds: Volts,
    #[serde(default)]
    arcing: bool,
    /// What its arc has given off.
    #[serde(default)]
    burnt: Joules,
    current: Amps,
    /// Time since the current last rose past its law's operating multiple.
    over: Seconds,
    blew_after: Option<Seconds>,
    /// The step its law's decay was found for, and the decay ([`InverseTime::decay`]): an `exp` a step otherwise.
    decay: (Seconds, f64),
}

/// What each kind holds off, V, and what an arc over its own voltage meets in the wires and its roots, Ω (estimate); the current it dies at, A.
const HOLDS: [f64; 2] = [32.0, 250.0];
const ROOTS: f64 = 0.02;
const DIES: f64 = 0.5;

const fn any() -> Volts {
    Volts::new(f64::INFINITY)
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
            holds: Volts::new(HOLDS[0]),
            arcing: false,
            burnt: Joules::ZERO,
            current: Amps::ZERO,
            over: Seconds::ZERO,
            blew_after: None,
            decay: (Seconds::ZERO, 1.0),
        }
    }

    /// An industrial gG cartridge fuse of `rating` (IEC 60269-1, 16 to 100 A): about 80 mV dropped at its rating.
    #[must_use]
    pub fn cartridge(a: Node, b: Node, rating: Amps) -> Self {
        let (resistance, holds) = (Ohms::new(0.08 / rating.value()), Volts::new(HOLDS[1]));
        Self { resistance, holds, law: GG_FUSE, ..Self::blade(a, b, rating) }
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

    /// Whether it burns on, blown, on a voltage it can't hold off, and what that has given off.
    #[must_use]
    pub const fn arcing(&self) -> (bool, Joules) {
        (self.arcing, self.burnt)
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
        (self.arcing, self.burnt) = (false, Joules::ZERO);
    }

    /// The current its arc passes with `dv` across it, and its slope.
    fn arc(&self, dv: f64) -> (f64, f64) {
        let over = dv.abs() - self.holds.value();
        if self.arcing && over > 0.0 { ((over / ROOTS).copysign(dv), 1.0 / ROOTS) } else { (0.0, 0.0) }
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

    fn nonlinear(&self) -> bool {
        self.arcing
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        lines[0] = if self.arcing {
            let (i, slope) = self.arc(at(v, 0) - at(v, 1));
            line(i, slope)
        } else {
            conductance(v, (0, 1), self.conductance())
        };
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        if self.blown {
            let dv = at(v, 0) - at(v, 1);
            self.current = Amps::new(self.arc(dv).0);
            self.burnt += Joules::new((self.current.value() * dv).max(0.0) * ctx.dt.value());
            self.arcing &= self.current.value().abs() > DIES;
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
            self.arcing = true;
            self.blew_after = Some(self.over);
        }
    }
}
