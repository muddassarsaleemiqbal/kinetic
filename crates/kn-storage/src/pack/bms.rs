//! A pack's battery management system (Plett, *Battery Management Systems*, vol. 2, 2015, ch. 1; UN ECE Regulation
//! No. 100 for the contactors' duty): main contactors with a pre-charge resistor, protection that opens them, the
//! current limits it publishes, and passive balancing by bleed resistors.
//!
//! It opens the contactors at once on any cell above its over-voltage or below its under-voltage limit, a current
//! past its limit, a cell past its over-temperature, or a charge into a cell below its cold-charge limit (lithium
//! plates on graphite below about 0 °C), and latches the fault until it is reset. It opens too on insulation under
//! 500 Ω a volt (Regulation 100's for a circuit joined to alternating current), and on a pre-charge that does not
//! finish, and on an open interlock loop: a thin wire through every high-voltage plug whose pins part before the
//! plug's own, so the current is off before they do; and it will not close on a contactor it finds welded. One that does not watch its load goes by the current
//! alone, and takes a burnt pre-charge resistor for a load that is up.

use kn_units::{Amps, Ohms, Volts};

use super::poles::Poles;

/// The least insulation, Ω a volt (UN ECE Regulation No. 100, §5.1.3).
const INSULATION: f64 = 500.0;

/// How long pre-charge may take, s (**estimate**: some ten times what it takes, 200–500 ms), and the share of the pack's
/// voltage the load must reach.
const PRECHARGE: (f64, f64) = (3.0, 0.95);

/// A pack's current below which its BMS counts it as resting and balances, A (an estimate: a current sensor's offset
/// is of this order, and a cell's bleed is a few times it).
pub const RESTING: f64 = 0.01;

/// Where the main contactors stand.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Contactors {
    /// Open: the pack's terminals are dead.
    Open,
    /// The pre-charge relay closed through its resistor, charging the load's capacitance.
    Precharge,
    /// Closed.
    Closed,
}

/// Why the BMS opened the contactors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Fault {
    /// Cell `0` fell below the under-voltage limit.
    UnderVoltage(usize),
    /// Cell `0` rose above the over-voltage limit.
    OverVoltage(usize),
    /// The pack's current passed its limit.
    OverCurrent,
    /// Cell `0` passed the over-temperature limit.
    OverTemperature(usize),
    /// A charge came into a cell below the cold-charge limit.
    ColdCharge,
    /// Its insulation from the chassis fell below 500 Ω a volt.
    Insulation,
    /// Pre-charge did not bring the load up in time: a burnt resistor, or a load that drains it.
    Precharge,
    /// It was asked to close with a contactor welded.
    Welded,
    /// A high-voltage plug is out: its interlock loop is open.
    Interlock,
}

/// The BMS's settings and state.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bms {
    /// The cell under- and over-voltage limits, V.
    pub under_voltage: f64,
    /// The over-voltage limit, V.
    pub over_voltage: f64,
    /// The pack current limit either way, A.
    pub over_current: f64,
    /// The cell over-temperature limit, K.
    pub over_temperature: f64,
    /// The coldest a cell may be charged, K.
    pub cold_charge: f64,
    /// The pre-charge resistor, Ω.
    pub precharge: f64,
    /// The current below which pre-charge is complete, A.
    pub precharged: f64,
    /// A cell bleeds when it stands this far above the lowest, V.
    pub balance_window: f64,
    /// The bleed resistor, Ω.
    pub bleed: f64,
    /// Whether it watches its load's voltage and its contactors' tips; without, it goes by the current alone.
    pub watches: bool,
    pub(crate) contactors: Contactors,
    pub(crate) fault: Option<Fault>,
    pub(crate) poles: Poles,
    /// How long it has been pre-charging, s.
    charging: f64,
    /// Whether a high-voltage plug is out.
    unplugged: bool,
}

impl Bms {
    /// A BMS for cells with the voltage window `(under, over)` (V), a current limit (A) and the given temperature
    /// limits (K), with the design's pre-charge (33 Ω) and balancing (5 mV, 33 Ω); contactors open.
    #[must_use]
    pub const fn new(window: (f64, f64), over_current: f64, over_temperature: f64, cold_charge: f64) -> Self {
        Self {
            under_voltage: window.0,
            over_voltage: window.1,
            over_current,
            over_temperature,
            cold_charge,
            precharge: 33.0,
            precharged: 0.05,
            balance_window: 0.005,
            bleed: 33.0,
            watches: true,
            contactors: Contactors::Open,
            fault: None,
            poles: Poles::SOUND,
            charging: 0.0,
            unplugged: false,
        }
    }

    /// Asks it to close: through pre-charge, and not with a fault latched or, if it
    /// [watches](Self::watches) for one, a contactor welded.
    pub const fn close(&mut self) {
        if self.fault.is_some() || !matches!(self.contactors, Contactors::Open) {
            return;
        }
        let [positive, negative] = self.poles.welded;
        if self.unplugged {
            self.fault = Some(Fault::Interlock);
        } else if self.watches && (positive || negative) {
            self.fault = Some(Fault::Welded);
        } else {
            self.contactors = Contactors::Precharge;
            self.charging = 0.0;
        }
    }

    /// Sets the voltage across its load (the inverter's capacitors), which its contactors make onto and which it waits
    /// for in pre-charge if it [watches](Self::watches). Without it, no contactor welds.
    pub const fn sense(&mut self, load: Volts) {
        self.poles.load = Some(load.value());
    }

    /// Sets the making current past which a contactor welds.
    pub const fn set_making_limit(&mut self, limit: Amps) {
        self.poles.making = limit.value();
    }

    /// Sets the most current its contactors can break.
    pub const fn set_breaking_limit(&mut self, limit: Amps) {
        self.poles.breaking = limit.value();
    }

    /// How much of its contactors' tips the currents they broke have cost, 1 all of them.
    #[must_use]
    pub const fn worn(&self) -> f64 {
        self.poles.worn
    }

    /// The largest inrush its contactors have made.
    #[must_use]
    pub const fn inrush(&self) -> Amps {
        Amps::new(self.poles.inrush)
    }

    /// Whether its positive and its negative contactor have welded.
    #[must_use]
    pub const fn welded(&self) -> [bool; 2] {
        self.poles.welded
    }

    /// Fits new contactors and a new pre-charge resistor.
    pub const fn mend(&mut self) {
        self.poles.welded = [false; 2];
        self.poles.burnt = false;
        self.poles.inrush = 0.0;
        self.poles.worn = 0.0;
    }

    /// Burns its pre-charge resistor open.
    pub const fn burn_precharge(&mut self) {
        self.poles.burnt = true;
    }

    /// Pulls a high-voltage plug, or pushes it home: the contactors open on the loop at the next step.
    pub const fn unplug(&mut self, out: bool) {
        self.unplugged = out;
    }

    /// Sets the resistance of its insulation from the chassis (infinite when sound).
    pub const fn set_insulation(&mut self, to_chassis: Ohms) {
        self.poles.insulation = to_chassis.value();
    }

    /// The current through a body of `body` between a live pole and the chassis, with `volts` on the pack: next to none
    /// while its insulation is sound.
    #[must_use]
    pub fn touched(&self, volts: Volts, body: Ohms) -> Amps {
        self.poles.touched(volts, body)
    }

    /// The contactors as they are told: positive and negative.
    const fn told(&self) -> [bool; 2] {
        [matches!(self.contactors, Contactors::Closed), !matches!(self.contactors, Contactors::Open)]
    }

    /// What stands in the pack's path, Ω: `None` where it is open, which welded contactors may not leave it.
    pub(crate) fn path(&self) -> Option<f64> {
        self.poles.path(self.told(), matches!(self.contactors, Contactors::Precharge), self.precharge)
    }

    /// Before a step: the contactors make onto the load from a pack of open voltage and resistance `line`.
    pub(crate) fn make(&mut self, line: (f64, f64)) {
        self.poles.make(self.told(), line);
    }

    /// After a step that ran `current` A through the contactors.
    pub(crate) const fn carried(&mut self, current: f64) {
        self.poles.carried = current;
    }

    /// After a step of `dt` s: opens on a pack of `volts` whose insulation is gone, or whose pre-charge takes too long.
    pub(crate) fn guard(&mut self, volts: f64, dt: f64) {
        if matches!(self.contactors, Contactors::Precharge) {
            self.charging += dt;
        }
        let fault = if matches!(self.contactors, Contactors::Open) {
            None
        } else if self.unplugged {
            Some(Fault::Interlock)
        } else if self.poles.insulation < INSULATION * volts {
            Some(Fault::Insulation)
        } else if self.charging > PRECHARGE.0 && matches!(self.contactors, Contactors::Precharge) {
            Some(Fault::Precharge)
        } else {
            None
        };
        if fault.is_some() {
            self.fault = fault;
            self.open();
        }
    }

    /// Whether the load is up: its voltage near the pack's where it is measured, else the current down.
    fn precharged(&self, volts: f64, current: f64) -> bool {
        match self.poles.load {
            Some(load) if self.watches => load >= PRECHARGE.1 * volts,
            _ => current.abs() < self.precharged,
        }
    }

    /// Opens the contactors: on more than they can break, their arc welds them.
    pub const fn open(&mut self) {
        if matches!(self.contactors, Contactors::Closed) {
            self.poles.part(self.told());
        }
        self.contactors = Contactors::Open;
    }

    /// Clears a latched fault (the contactors stay open).
    pub const fn reset(&mut self) {
        self.fault = None;
    }

    /// The contactors.
    #[must_use]
    pub const fn contactors(&self) -> Contactors {
        self.contactors
    }

    /// The latched fault, if any.
    #[must_use]
    pub const fn fault(&self) -> Option<Fault> {
        self.fault
    }

    /// Checks the step's cells (their terminal voltages and temperatures) and the pack current (discharge positive),
    /// opening on a fault; finishes pre-charge once the current has fallen.
    pub fn check(&mut self, volts: &[f64], temperatures: &[f64], current: f64) {
        if matches!(self.contactors, Contactors::Open) {
            return;
        }
        let mut fault = None;
        for (k, (&v, &t)) in volts.iter().zip(temperatures).enumerate() {
            if v < self.under_voltage && current > 0.0 {
                fault = fault.or(Some(Fault::UnderVoltage(k)));
            } else if v > self.over_voltage && current < 0.0 {
                fault = fault.or(Some(Fault::OverVoltage(k)));
            }
            if t > self.over_temperature {
                fault = fault.or(Some(Fault::OverTemperature(k)));
            }
            if t < self.cold_charge && current < 0.0 {
                fault = fault.or(Some(Fault::ColdCharge));
            }
        }
        if current.abs() > self.over_current {
            fault = fault.or(Some(Fault::OverCurrent));
        }
        if fault.is_some() {
            self.fault = fault;
            self.open();
        } else if matches!(self.contactors, Contactors::Precharge) && self.precharged(volts.iter().sum(), current) {
            self.contactors = Contactors::Closed;
        }
    }

    /// Watches a step whose cells were not looked at, `volts` across them in all: the current's limit, and pre-charge's end.
    pub(crate) fn glance(&mut self, volts: f64, current: f64) {
        if matches!(self.contactors, Contactors::Open) {
        } else if current.abs() > self.over_current {
            self.fault = Some(Fault::OverCurrent);
            self.open();
        } else if matches!(self.contactors, Contactors::Precharge) && self.precharged(volts, current) {
            self.contactors = Contactors::Closed;
        }
    }

    /// The largest discharge (`.0`) and charge (`.1`) currents it allows now, A: none when open; none to charge with a
    /// cell below the cold-charge limit; each tapering to zero over the last 0.1 V of the window.
    #[must_use]
    pub fn limits(&self, volts: &[f64], temperatures: &[f64]) -> (f64, f64) {
        if !matches!(self.contactors, Contactors::Closed) {
            return (0.0, 0.0);
        }
        let low = volts.iter().copied().fold(f64::INFINITY, kn_math::det::min);
        let high = volts.iter().copied().fold(f64::NEG_INFINITY, kn_math::det::max);
        let cold = temperatures.iter().copied().fold(f64::INFINITY, kn_math::det::min);
        let taper = |margin: f64| kn_math::det::clamp(margin / 0.1, 0.0, 1.0);
        let discharge = self.over_current * taper(low - self.under_voltage);
        let charge = if cold < self.cold_charge { 0.0 } else { self.over_current * taper(self.over_voltage - high) };
        (discharge, charge)
    }

    /// Which cells bleed: those more than the window above the lowest, while the pack charges or rests. It rests
    /// below [`RESTING`] either way: a network's solve leaves an open pack a current of rounding, not zero.
    pub fn balance(&self, volts: &[f64], current: f64, bleeding: &mut [bool]) {
        let low = volts.iter().copied().fold(f64::INFINITY, kn_math::det::min);
        for (b, &v) in bleeding.iter_mut().zip(volts) {
            *b = current <= RESTING && v - low > self.balance_window;
        }
    }
}
