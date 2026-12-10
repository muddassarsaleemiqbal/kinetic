//! Parts the benches share: a copper cable with its own heat node, a three-phase cable's conductors' heat nodes,
//! and the readings every bench formats.
//!
//! A cable's heat node holds its conductor's and insulation's heat capacity and loses heat to the air through a
//! combined convection and radiation coefficient of 10 W/(m²·K) over its outer surface (Incropera & DeWitt,
//! *Fundamentals of Heat and Mass Transfer*, 6th ed., table 1.1 and section 9.6, for a small horizontal cylinder in
//! still air). Its insulation is PVC 0.8 mm thick (IEC 60227-3 for 1.5–2.5 mm²). Its rating is the current that
//! holds the conductor at PVC's 70 °C limit (IEC 60364-5-52) by that same balance; for 2.5 mm² it comes to 25 A,
//! where the standard's table B.52.4 gives 24 A for method C.

use kn_net::dc::Cable;
use kn_net::heat::{Convection, HeatCapacity, HeatSource};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{JoulesPerKelvin, Kelvin, Meters, SquareMeters, WattsPerKelvin};

use crate::labs::networks::kit::Flow;

/// The air around the benches, 20 °C.
pub(super) const AIR: Kelvin = Kelvin::STANDARD_AMBIENT;
/// Copper's volumetric heat capacity, J/(m³·K): 8,960 kg/m³ × 385 J/(kg·K).
const COPPER_RHO_C: f64 = 8960.0 * 385.0;
/// PVC's, J/(m³·K): 1,380 kg/m³ × 1,000 J/(kg·K).
const PVC_RHO_C: f64 = 1380.0 * 1000.0;
/// PVC insulation's thickness, m.
const INSULATION: f64 = 0.8e-3;
/// The surface coefficient in still air, W/(m²·K).
const SURFACE: f64 = 10.0;
/// PVC's conductor temperature limit, K (70 °C).
const LIMIT: f64 = 343.15;
/// Copper's resistivity at 20 °C (IEC 60028) and its temperature coefficient.
const RHO_20: f64 = 1.7241e-8;
const ALPHA: f64 = 0.003_93;
/// The flow view's scale for current: 0.1 m/s of pulse travel per ampere, up to 4 m/s.
pub(super) const PULSE_PER_AMP: f64 = 0.1;
pub(super) const PULSE_MAX: f64 = 4.0;

/// A cable in a network: its element, its ends, its cross-section and its rating.
#[derive(Clone, Copy, Debug)]
pub(super) struct Conductor {
    /// The element.
    pub(super) cable: Handle<Cable>,
    /// Its ends.
    pub(super) ends: [Node; 2],
    /// Its cross-section, mm².
    pub(super) mm2: f64,
    /// Its length, m.
    pub(super) length: f64,
    /// Its rating, A.
    pub(super) rating: f64,
}

/// A PVC-insulated copper conductor's heat capacity (J/K) and loss to the air (W/K) over `length` metres of
/// `mm2` square millimetres.
fn thermal(length: f64, mm2: f64) -> (f64, f64) {
    let area = mm2 * 1e-6;
    let d = 2.0 * libm::sqrt(area / core::f64::consts::PI);
    let outer = d + 2.0 * INSULATION;
    let insulation = core::f64::consts::FRAC_PI_4 * (outer * outer - d * d);
    let ua = SURFACE * core::f64::consts::PI * outer * length;
    ((COPPER_RHO_C * area + PVC_RHO_C * insulation) * length, ua)
}

/// A conductor's heat node in `net`, at the air's temperature, losing heat to it.
fn heat_node(net: &mut Network<f64>, length: f64, mm2: f64) -> Node {
    let (capacity, ua) = thermal(length, mm2);
    let heat = net.node(Domain::Thermal);
    net.add(HeatCapacity::new(heat, JoulesPerKelvin::new(capacity), AIR));
    net.add(Convection::new(heat, WattsPerKelvin::new(ua), AIR));
    heat
}

/// Adds a PVC-insulated copper cable of `length` metres and `mm2` square millimetres between `a` and `b`, with its
/// heat node.
pub(super) fn cable(net: &mut Network<f64>, a: Node, b: Node, length: f64, mm2: f64) -> Conductor {
    let heat = heat_node(net, length, mm2);
    let cable = net.add(Cable::copper(a, b, heat, Meters::new(length), SquareMeters::new(mm2 * 1e-6)));
    Conductor { cable, ends: [a, b], mm2, length, rating: rating(mm2) }
}

/// One conductor of a three-phase cable in a heat network: its heat node and the source its I²R feeds
/// (`kn_net::ac::Line::losses`).
#[derive(Clone, Copy, Debug)]
pub(super) struct Core {
    pub(super) node: Node,
    pub(super) source: Handle<HeatSource>,
}

/// Adds the heat node of one conductor of a PVC-insulated copper cable, as [`cable`]'s, and the source its I²R
/// feeds.
pub(super) fn core_heat(net: &mut Network<f64>, length: f64, mm2: f64) -> Core {
    let node = heat_node(net, length, mm2);
    Core { node, source: net.add(HeatSource::new(node)) }
}

/// A PVC-insulated copper conductor's rating, A: the current that holds it at 70 °C in still air by the balance
/// above (per metre, so independent of length).
pub(super) fn rating(mm2: f64) -> f64 {
    let area = mm2 * 1e-6;
    let outer = 2.0 * libm::sqrt(area / core::f64::consts::PI) + 2.0 * INSULATION;
    let ua = SURFACE * core::f64::consts::PI * outer;
    let r_hot = RHO_20 * (1.0 + ALPHA * (LIMIT - AIR.value())) / area;
    libm::sqrt(ua * (LIMIT - AIR.value()) / r_hot)
}

impl Conductor {
    /// What the flow view shows for it: pulses at its current's speed, as bright as its voltage against
    /// `class` volts, glowing past its rating.
    pub(super) fn flow(&self, net: &Network<f64>, class: f64) -> Flow {
        let Some(c) = net.get(self.cable) else { return Flow::default() };
        let i = c.current().value();
        let v = net.potential(self.ends[0]).abs().max(net.potential(self.ends[1]).abs());
        Flow {
            speed: (i * PULSE_PER_AMP).clamp(-PULSE_MAX, PULSE_MAX),
            bright: (v / class).clamp(0.0, 1.0),
            overload: (i.abs() / self.rating - 1.0).clamp(0.0, 1.0),
            heat: c.temperature().value(),
        }
    }

    /// Its reading: current, the voltage at each end, its loss and its temperature.
    pub(super) fn read(&self, net: &Network<f64>, name: &str) -> String {
        let Some(c) = net.get(self.cable) else { return String::new() };
        let (va, vb) = (net.potential(self.ends[0]), net.potential(self.ends[1]));
        format!(
            "{name}: {:.1} mm² copper, {:.2} m\n{:.2} A (rated {:.0} A)\n{:.2} V to {:.2} V, drop {:.0} mV\n{:.2} W lost, conductor {:.1} °C",
            self.mm2,
            self.length,
            c.current().value(),
            self.rating,
            va,
            vb,
            (va - vb) * 1e3,
            c.heat().value(),
            c.temperature().to_celsius(),
        )
    }
}

/// Revolutions per minute from radians per second.
pub(super) fn rpm(rate: f64) -> f64 {
    rate * 60.0 / core::f64::consts::TAU
}

/// Smooths a timing for display.
pub(super) fn smooth(old: f64, new: f64) -> f64 {
    if old == 0.0 { new } else { 0.95 * old + 0.05 * new }
}
