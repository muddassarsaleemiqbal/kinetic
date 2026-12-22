//! An uninterruptible power supply (IEC 62040-3's class VFI, double conversion): a rectifier off the mains, a battery across what is between, and
//! an inverter that makes its load's voltage anew, single-phase, the AC network on both sides and its battery on a DC network of its own.
//!
//! - **The load** always hangs on the inverter, so a mains failure is nothing to it: only where the power comes from changes. The inverter's
//!   phase follows the mains' while there are any, no faster than a hertz, so that a bypass could be closed; without them it runs on
//!   at 50 Hz.
//! - **The rectifier** draws what the load and the inverter's losses take, and what charges the battery, at a power factor of one, as long
//!   as the mains are within its window. That is wider than a transfer switch's: it rides a poor supply without its battery.
//! - **The battery** gives the load when they are not, until its cells are down to 1.7 V; then the inverter stops and the load is
//!   dark. It starts again by itself with the mains. Charging is at a tenth of its ampere-hours, and tapers over the last twentieth.
//! - **Overload.** It holds 1.25 times its rating for half a minute, more for a tenth of a second, and then stops until it is reset.

use core::f64::consts::TAU;

use kn_math::Complex;
use kn_net_core::{Domain, Handle, Network, Node, Norton, NortonEquivalent};
use kn_net_dc::Battery;
use kn_units::{Coulombs, Ohms, Seconds, Volts, Watts};

/// The least its inverter runs on, V a cell.
const CELL: f64 = 1.70;
/// The mains it takes: their least and most voltage, a share of rated.
const TAKES: (f64, f64) = (0.80, 1.15);
/// The frequency it runs on at by itself, Hz, and how fast its phase follows the mains', rad/s.
const OWN: f64 = 50.0;
const FOLLOWS: f64 = TAU;
/// Its output's impedance and the least its rectifier reads the mains at, a share of rated.
const BEHIND: f64 = 0.02;
const LEAST: f64 = 0.1;
/// An hour, s.
const HOUR: f64 = 3_600.0;
/// How long it holds an overload of up to a quarter, and any other, s.
const HOLDS: (f64, f64) = (30.0, 0.1);

/// A supply's size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct UpsSpec {
    /// The most apparent power it gives for good, VA.
    pub rating: f64,
    /// Its output's voltage, and the mains' it is made for.
    pub volts: Volts,
    /// The share of what it takes from the DC side that its inverter gives.
    pub inverter: f64,
    /// The same of its rectifier, from the mains to the DC side.
    pub rectifier: f64,
    /// What it draws for itself.
    pub idle: Watts,
    /// Its battery's cells in series.
    pub cells: u8,
    /// The battery's charge.
    pub charge: Coulombs,
    /// The battery's resistance.
    pub internal: Ohms,
}

impl UpsSpec {
    /// A 3 kVA supply for a rack of computers, eight 12 V batteries of 9 Ah in it (figures of the class; its losses are estimates).
    pub const RACK: Self = Self {
        rating: 3_000.0,
        volts: Volts::new(230.0),
        inverter: 0.95,
        rectifier: 0.96,
        idle: Watts::new(60.0),
        cells: 48,
        charge: Coulombs::new(9.0 * HOUR),
        internal: Ohms::new(0.12),
    };
}

/// What it is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum UpsState {
    /// Its load on the mains through both conversions.
    #[default]
    Mains,
    /// Its load on its battery.
    Battery,
    /// Its battery down and no mains: its load dark.
    Flat,
    /// Stopped by an overload.
    Tripped,
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct UpsReading {
    /// What it is doing.
    pub state: UpsState,
    /// Its output's voltage, a share of rated, and its load, W and VA.
    pub output: f64,
    /// The load's active power.
    pub watts: f64,
    /// The load's apparent power.
    pub load: f64,
    /// What it draws from the mains, W.
    pub draws: f64,
    /// Its battery's voltage and charge, 0 to 1.
    pub battery: f64,
    /// The battery's charge.
    pub charge: f64,
}

/// A supply between two pairs of nodes on an AC network.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Ups {
    spec: UpsSpec,
    input: Handle<Norton<Complex>>,
    output: Handle<Norton<Complex>>,
    dc: Network<f64>,
    battery: Handle<Battery>,
    link: Handle<Norton<f64>>,
    /// Its output's phase against its own 50 Hz clock's start, rad.
    phase: f64,
    /// How long it has been overloaded, s.
    hot: f64,
    reading: UpsReading,
}

/// `x` brought within half a turn of nothing.
fn turn(x: f64) -> f64 {
    x - TAU * libm::floor(x / TAU + 0.5)
}

impl Ups {
    /// One of `spec` on `net` from `mains` (line and neutral) to `load`, its battery charged.
    #[must_use]
    pub fn new(net: &mut Network<Complex>, spec: UpsSpec, mains: [Node; 2], load: [Node; 2]) -> Self {
        let mut dc = Network::<f64>::default();
        let rail = dc.node(Domain::Electric);
        let t = Node::REFERENCE;
        let battery = dc.add(Battery::lead_acid(rail, t, spec.cells, spec.internal, spec.charge));
        let link = dc.add(Norton::new(&[rail, t]));
        let (input, output) = (net.add(Norton::new(&mains)), net.add(Norton::new(&load)));
        let cells = f64::from(spec.cells);
        let reading = UpsReading { battery: 2.12 * cells, charge: 1.0, ..UpsReading::default() };
        Self { spec, input, output, dc, battery, link, phase: 0.0, hot: 0.0, reading }
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> UpsReading {
        self.reading
    }

    /// Starts it again after an overload.
    pub fn reset(&mut self) {
        if self.reading.state == UpsState::Tripped {
            (self.reading.state, self.hot) = (UpsState::Flat, 0.0);
        }
    }

    fn gives(&self) -> bool {
        matches!(self.reading.state, UpsState::Mains | UpsState::Battery)
    }

    /// Before the AC network's step: stamps its rectifier's draw and its inverter's voltage, in the network's frame at `frame` (its angle,
    /// rad, and its frequency, rad/s).
    pub fn before(&mut self, net: &mut Network<Complex>, frame: (f64, f64)) {
        let rated = self.spec.volts.value();
        if let Some(n) = net.get_mut(self.input) {
            // What it draws, over the square of the voltage it last had: at a steady voltage, its power.
            let last = across(n) / rated;
            let square = kn_math::det::max(last * last, LEAST * LEAST) * rated * rated;
            let y = self.reading.draws / square;
            n.set(NortonEquivalent::two_terminal(Complex::real(y), Complex::ZERO));
        }
        let behind = Complex::real(BEHIND * rated * rated / self.spec.rating);
        let emf = if self.gives() { rated } else { 0.0 };
        let emf = Complex::polar(emf, self.phase - frame.0);
        let equivalent = if self.gives() { NortonEquivalent::thevenin(emf, behind) } else { None };
        if let Some(n) = net.get_mut(self.output) {
            n.set(equivalent.unwrap_or_else(|| NortonEquivalent::open(2)));
        }
    }

    /// After the AC network's step of `dt`: what its load took, its battery, and what it does next.
    pub fn after(&mut self, net: &Network<Complex>, frame: (f64, f64), dt: Seconds) {
        let rated = self.spec.volts.value();
        let (volts, power) = net.get(self.output).map_or((0.0, Complex::ZERO), |n| {
            let i = n.currents().first().copied().unwrap_or(Complex::ZERO);
            (across(n), drop(n) * i.conj())
        });
        let mains = net.get(self.input).map_or(Complex::ZERO, drop);
        // Its phase: after the mains' while there are any, on its own clock without.
        let held = mains.abs() / rated;
        let good = held > TAKES.0 && held < TAKES.1;
        self.phase += OWN * TAU * dt.value();
        if good {
            let off = turn(mains.arg() + frame.0 + frame.1 * dt.value() - self.phase);
            let most = FOLLOWS * dt.value();
            self.phase += kn_math::det::clamp(off, -most, most);
        }
        self.phase = turn(self.phase);
        let (watts, load) = (power.re, power.abs());
        self.overloads(load, dt.value());
        let takes = if self.gives() { watts / self.spec.inverter } else { 0.0 } + self.spec.idle.value();
        let charges = self.store(good, takes, dt);
        let r = &mut self.reading;
        (r.output, r.watts, r.load) = (volts / rated, watts, load);
        r.draws = if good { (takes + charges) / self.spec.rectifier } else { 0.0 };
    }

    fn overloads(&mut self, load: f64, dt: f64) {
        let over = load / self.spec.rating;
        let holds = if over > 1.25 { HOLDS.1 } else { HOLDS.0 };
        self.hot = if over > 1.02 { self.hot + dt / holds } else { kn_math::det::max(self.hot - dt / HOLDS.0, 0.0) };
        if self.hot >= 1.0 {
            self.reading.state = UpsState::Tripped;
        }
    }

    /// The battery's step with the mains `good` or not and its DC side taking `takes`, W; says what goes into the battery, W.
    fn store(&mut self, good: bool, takes: f64, dt: Seconds) -> f64 {
        let cells = f64::from(self.spec.cells);
        let volts = kn_math::det::max(self.reading.battery, cells);
        let tripped = self.reading.state == UpsState::Tripped;
        let equivalent = if good {
            // A constant current until the cells are nearly full, then less and less of it.
            let most = 0.1 * self.spec.charge.value() / HOUR;
            let short = 1.0 - self.reading.charge;
            NortonEquivalent::two_terminal(0.0, most * kn_math::det::clamp(short / 0.05, 0.0, 1.0))
        } else if self.reading.state == UpsState::Flat || tripped {
            NortonEquivalent::open(2)
        } else {
            NortonEquivalent::two_terminal(takes / (volts * volts), 0.0)
        };
        if let Some(l) = self.dc.get_mut(self.link) {
            l.set(equivalent);
        }
        if self.dc.step(dt).is_err() {
            return 0.0;
        }
        let into = self.dc.get(self.battery).map_or(0.0, |b| {
            (self.reading.battery, self.reading.charge) = (b.terminal_voltage().value(), b.state_of_charge());
            -b.current().value() * b.terminal_voltage().value()
        });
        let down = self.reading.battery < CELL * cells;
        self.reading.state = match self.reading.state {
            UpsState::Tripped => UpsState::Tripped,
            _ if good => UpsState::Mains,
            UpsState::Flat => UpsState::Flat,
            _ if down => UpsState::Flat,
            _ => UpsState::Battery,
        };
        if good { kn_math::det::max(into, 0.0) } else { 0.0 }
    }
}

/// A two-terminal element's drop.
fn drop(n: &Norton<Complex>) -> Complex {
    let v = n.potentials();
    v.first().copied().unwrap_or(Complex::ZERO) - v.get(1).copied().unwrap_or(Complex::ZERO)
}

/// Its size.
fn across(n: &Norton<Complex>) -> f64 {
    drop(n).abs()
}

#[cfg(test)]
mod tests;
