//! An unearthed (IT) system's insulation monitor (IEC 61557-8), as far as a phasor network can carry one: its
//! measuring impedance from the system's star point to earth, and an alarm when the star point is displaced from
//! earth by more than its setting.
//!
//! A real monitor injects a small direct (or slowly alternating) voltage between the system and earth and reads the
//! insulation resistance from the current that returns, which the capacitances to earth do not pass. A phasor
//! network carries the fundamental only, so this one reads what that fundamental shows of a fault: a healthy,
//! balanced system's star point sits at earth, and a phase that touches earth pulls the star point toward that
//! phase's voltage (all of it at a bolted fault). The alarm is a neutral-displacement alarm set by voltage; the
//! supply stays live, as IEC 60364-4-41 section 411.6 asks of the first fault.

use kn_math::Complex;
use kn_units::{Amps, Ohms, Volts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// An insulation monitor. Terminals: the system's star point, then earth.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct InsulationMonitor {
    terminals: [Node; 2],
    impedance: Ohms,
    alarm: Volts,
    displacement: Complex,
    alarming: bool,
}

impl InsulationMonitor {
    /// A monitor of measuring `impedance` (typically 100 kΩ or more) that alarms when the star point stands more
    /// than `alarm` from earth.
    #[must_use]
    pub fn new(terminals: [Node; 2], impedance: Ohms, alarm: Volts) -> Self {
        Self { terminals, impedance, alarm, displacement: Complex::ZERO, alarming: false }
    }

    fn admittance(&self) -> Complex {
        Complex::real(1.0 / kn_math::det::max(self.impedance.value(), 1e-9))
    }

    /// Whether it alarms.
    #[must_use]
    pub fn alarming(&self) -> bool {
        self.alarming
    }

    /// The star point's voltage to earth (RMS).
    #[must_use]
    pub fn displacement(&self) -> Volts {
        Volts::new(self.displacement.abs())
    }

    /// The current through its measuring impedance (RMS).
    #[must_use]
    pub fn current(&self) -> Amps {
        Amps::new((self.displacement * self.admittance()).abs())
    }
}

impl Element<Complex> for InsulationMonitor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = self.admittance();
        between(flows, jac, 2, (0, 1), (at(v, 0) - at(v, 1)) * y, y);
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, _: &Ctx, v: &[Complex]) {
        self.displacement = at(v, 0) - at(v, 1);
        self.alarming = self.displacement.abs() > self.alarm.value();
    }
}
