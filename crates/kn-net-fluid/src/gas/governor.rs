//! A compressor's governor and unloader: it lets a vehicle's compressor, which its engine turns all the time, fill the
//! system up to a cut-out pressure and then blows what it makes to the atmosphere until the system has fallen to the
//! cut-in (49 CFR §571.121 S5.1.1.1 asks a cut-in of 100 psi at least; the Bosch *Automotive Handbook*, compressed-air
//! equipment). Its check valve keeps the system's air behind it, and its blow-off is what takes a dryer's water out
//! ([`super::Dryer`]).

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, KilogramsPerSecond, Pascals};

use super::orifice::Orifice;

/// A governor between a compressor's line, the system and the atmosphere.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Governor {
    terminals: [Node; 3],
    check: Orifice,
    blow_off: Orifice,
    /// The system's gauge pressures it loads the compressor at and unloads it at.
    cut: [f64; 2],
    unloaded: bool,
    passed: f64,
    blown: f64,
}

impl Governor {
    /// Between `line` and `system`, loading the compressor at the first of `cut` and unloading it at the second; its
    /// check valve of sonic conductance `check` and its blow-off of `blow_off`, both of critical pressure ratio
    /// `critical`. It starts loaded.
    #[must_use]
    pub fn new(
        line: Node,
        system: Node,
        cut: [Pascals; 2],
        [check, blow_off]: [CubicMetersPerSecondPascal; 2],
        critical: f64,
    ) -> Self {
        Self {
            terminals: [line, system, Node::REFERENCE],
            check: Orifice::new(check, critical),
            blow_off: Orifice::new(blow_off, critical),
            cut: cut.map(Pascals::value),
            unloaded: false,
            passed: 0.0,
            blown: 0.0,
        }
    }

    /// Whether it is blowing the compressor's air off.
    #[must_use]
    pub fn unloaded(&self) -> bool {
        self.unloaded
    }

    /// The mass flow into the system and off to the atmosphere at the last commit.
    #[must_use]
    pub fn flows(&self) -> (KilogramsPerSecond, KilogramsPerSecond) {
        (KilogramsPerSecond::new(self.passed), KilogramsPerSecond::new(self.blown))
    }
}

impl Element<f64> for Governor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let mut flow = |j: usize, (q, di, dj): (f64, f64, f64)| {
            add(flows, 0, q);
            add(flows, j, -q);
            add(jac, 0, di);
            add(jac, j, dj);
            add(jac, 3 * j, -di);
            add(jac, 4 * j, -dj);
        };
        flow(1, self.check.one_way(at(v, 0), at(v, 1)));
        if self.unloaded {
            flow(2, self.blow_off.law(at(v, 0), at(v, 2)));
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let (line, system, out) = (at(v, 0), at(v, 1), at(v, 2));
        self.passed = self.check.one_way(line, system).0;
        self.blown = if self.unloaded { self.blow_off.law(line, out).0 } else { 0.0 };
        let [cut_in, cut_out] = self.cut;
        if system >= cut_out {
            self.unloaded = true;
        } else if system <= cut_in {
            self.unloaded = false;
        }
    }
}
