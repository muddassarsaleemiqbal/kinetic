//! A train's brake distributor (control valve): it brakes its wagon in proportion to how far the brake pipe has fallen
//! below the pressure it was charged to, as UIC 540 and EN 15355 ask of a graduated distributor. Its nodes are the
//! brake pipe, the auxiliary reservoir that stores the wagon's braking air, the brake cylinder and the control
//! reservoir that remembers the pipe's charged pressure; the caller puts a receiver at each of the last three.
//!
//! - **Charging:** the pipe charges the auxiliary reservoir through a check valve, and, while the brake is released,
//!   the control reservoir through a choke both ways. So the control reservoir follows a pipe that falls slowly, a
//!   leak or a driver's valve trimming the pressure, and the brake stays off (insensitivity: EN 15355 asks no
//!   application from a fall of 0.3 bar in 60 s); it lags a pipe that falls at a service rate (sensitivity: it must
//!   apply on 0.6 bar in 6 s).
//! - **Application:** once the control reservoir stands `APPLY` above the pipe, a piston cuts the control reservoir off,
//!   holding the charged pressure, and a self-lapping relay ([`super::relay`]) fills the cylinder from the auxiliary
//!   reservoir toward `k (p_control − p_pipe)`, at most the full pressure: UIC 540's 3.8 bar at a 1.5 bar fall from a
//!   5 bar pipe, `k` 3.8/1.5. A deeper fall, an emergency's vented pipe, gives the full pressure and no more.
//! - **Release:** as the pipe rises again the target falls with it (graduated release), the relay exhausting the
//!   cylinder, and once the pipe is back within `RELEASE` of the control reservoir the brake is released: the target is
//!   the atmosphere and the control reservoir is joined to the pipe again.
//!
//! The application and release chokes set the cylinder's filling and release times, which UIC 540 gives for goods
//! (G: 18 to 30 s to 95 % of full, 45 to 60 s back to 0.4 bar) and passenger (P: 3 to 5 s and 15 to 20 s) trains. The
//! target is set from the pressures at the last commit; the relay's openings follow the cylinder within the step.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, Pascals};

use super::orifice::Orifice;
use super::relay::Lap;

/// The fall of the pipe below the control reservoir at which the brake applies, Pa (0.1 bar; this crate's choice,
/// well under the 0.6 bar EN 15355's sensitivity test drops it).
const APPLY: f64 = 1.0e4;
/// How near the pipe must come back to the control reservoir for the brake to release, Pa (0.05 bar).
const RELEASE: f64 = 5.0e3;

/// A distributor's settings.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Graduation {
    /// Cylinder pressure per unit fall of the pipe: 3.8/1.5 to UIC 540.
    pub ratio: f64,
    /// The full cylinder pressure, gauge.
    pub full: Pascals,
    /// The sonic conductances of the auxiliary reservoir's charging check valve, of the control reservoir's choke,
    /// of the application and of the release chokes.
    pub chokes: [CubicMetersPerSecondPascal; 4],
    /// The chokes' critical pressure ratio.
    pub critical: f64,
}

/// A brake distributor between a brake pipe, an auxiliary reservoir, a brake cylinder and a control reservoir.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Distributor {
    /// Pipe, auxiliary reservoir, cylinder, control reservoir and the atmosphere.
    terminals: [Node; 5],
    charge: Orifice,
    control: Orifice,
    lap: Lap,
    ratio: f64,
    full: f64,
    applied: bool,
}

impl Distributor {
    /// Between brake pipe `pipe`, auxiliary reservoir `auxiliary`, brake cylinder `cylinder` and control reservoir
    /// `control`, released.
    #[must_use]
    pub fn new(pipe: Node, auxiliary: Node, cylinder: Node, control: Node, graduation: Graduation) -> Self {
        let [charge, choke, apply, release] = graduation.chokes;
        Self {
            terminals: [pipe, auxiliary, cylinder, control, Node::REFERENCE],
            charge: Orifice::new(charge, graduation.critical),
            control: Orifice::new(choke, graduation.critical),
            lap: Lap::new(apply, release, graduation.critical),
            ratio: graduation.ratio,
            full: graduation.full.value(),
            applied: false,
        }
    }

    /// Whether it is applying its brake (the control reservoir cut off), at the last commit.
    #[must_use]
    pub fn applied(&self) -> bool {
        self.applied
    }

    /// The cylinder pressure it is filling toward, at the last commit.
    #[must_use]
    pub fn target(&self) -> Pascals {
        Pascals::new(self.lap.target)
    }
}

impl Element<f64> for Distributor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (p, a, c, k, x) = (at(v, 0), at(v, 1), at(v, 2), at(v, 3), at(v, 4));
        // `jac[i · 5 + j]`: the flow out of terminal `i` in terminal `j`'s pressure. A flow `q` from `i` to `j`.
        let mut flow = |i: usize, j: usize, (q, di, dj): (f64, f64, f64)| {
            add(flows, i, q);
            add(flows, j, -q);
            add(jac, i * 5 + i, di);
            add(jac, i * 5 + j, dj);
            add(jac, j * 5 + i, -di);
            add(jac, j * 5 + j, -dj);
        };
        flow(0, 1, self.charge.one_way(p, a));
        if !self.applied {
            flow(0, 3, self.control.law(p, k));
        }
        let passed = self.lap.pass(a, c, x);
        flow(1, 2, (passed.fed[0], passed.fed[1], passed.fed[2]));
        flow(2, 4, (passed.vented[0], passed.vented[1], passed.vented[2]));
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let fall = at(v, 3) - at(v, 0);
        if self.applied && fall < RELEASE {
            self.applied = false;
        } else if !self.applied && fall > APPLY {
            self.applied = true;
        }
        self.lap.target = if self.applied { (self.ratio * fall).clamp(0.0, self.full) } else { 0.0 };
    }
}
