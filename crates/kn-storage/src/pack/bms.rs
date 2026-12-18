//! A pack's battery management system (Plett, *Battery Management Systems*, vol. 2, 2015, ch. 1; UN ECE Regulation
//! No. 100 for the contactors' duty): main contactors with a pre-charge resistor, protection that opens them, the
//! current limits it publishes, and passive balancing by bleed resistors.
//!
//! It opens the contactors at once on any cell above its over-voltage or below its under-voltage limit, a current
//! past its limit, a cell past its over-temperature, or a charge into a cell below its cold-charge limit (lithium
//! plates on graphite below about 0 °C), and latches the fault until it is reset.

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
    pub(crate) contactors: Contactors,
    pub(crate) fault: Option<Fault>,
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
            contactors: Contactors::Open,
            fault: None,
        }
    }

    /// Asks it to close: through pre-charge, unless a fault is latched.
    pub const fn close(&mut self) {
        if self.fault.is_none() && matches!(self.contactors, Contactors::Open) {
            self.contactors = Contactors::Precharge;
        }
    }

    /// Opens the contactors.
    pub const fn open(&mut self) {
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
            self.contactors = Contactors::Open;
        } else if matches!(self.contactors, Contactors::Precharge) && current.abs() < self.precharged {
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
