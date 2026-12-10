//! Parts the scenes share: a copper cable with its own heat node, and a hose in segments with its oil's
//! compressibility at every node.
//!
//! A cable's heat node holds its conductor's and insulation's heat capacity and loses heat to still air at
//! 10 W/(m²·K) over its outer surface (Incropera & DeWitt, *Fundamentals of Heat and Mass Transfer*, 6th ed.,
//! table 1.1), with PVC insulation 0.8 mm thick (IEC 60227-3).

use kn_net::dc::Cable;
use kn_net::fluid::{Fluid, Hose, Volume};
use kn_net::heat::{Convection, HeatCapacity};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{CubicMeters, JoulesPerKelvin, Kelvin, Meters, SquareMeters, WattsPerKelvin};

/// Copper's and PVC's volumetric heat capacities, J/(m³·K).
const COPPER_RHO_C: f64 = 8960.0 * 385.0;
const PVC_RHO_C: f64 = 1380.0 * 1000.0;
/// PVC insulation's thickness, m, and the still-air surface coefficient, W/(m²·K).
const INSULATION: f64 = 0.8e-3;
const SURFACE: f64 = 10.0;

/// A PVC-insulated copper cable of `length` metres and `mm2` square millimetres from `a` to `b`, with its heat
/// node at the air's temperature.
pub(crate) fn cable(net: &mut Network<f64>, a: Node, b: Node, length: f64, mm2: f64) -> Handle<Cable> {
    let area = mm2 * 1e-6;
    let d = 2.0 * libm::sqrt(area / core::f64::consts::PI);
    let outer = d + 2.0 * INSULATION;
    let insulation = core::f64::consts::FRAC_PI_4 * (outer * outer - d * d);
    let capacity = (COPPER_RHO_C * area + PVC_RHO_C * insulation) * length;
    let ua = SURFACE * core::f64::consts::PI * outer * length;
    let air = Kelvin::STANDARD_AMBIENT;
    let heat = net.node(Domain::Thermal);
    net.add(HeatCapacity::new(heat, JoulesPerKelvin::new(capacity), air));
    net.add(Convection::new(heat, WattsPerKelvin::new(ua), air));
    net.add(Cable::copper(a, b, heat, Meters::new(length), SquareMeters::new(area)))
}

/// A hose of `bore` and `length` from `a` to `b` in `segments` segments: a node between each, and each segment's
/// oil volume split between its two ends (the lumped line of Merritt, *Hydraulic Control Systems*, section 2.3).
pub(crate) fn hose(
    net: &mut Network<f64>,
    (a, b): (Node, Node),
    (bore, length, segments): (f64, f64, u32),
    fluid: Fluid,
) -> Vec<Handle<Hose>> {
    let n = segments.max(1);
    let piece = length / f64::from(n);
    let half_volume = core::f64::consts::FRAC_PI_4 * bore * bore * piece / 2.0;
    let mut out = Vec::new();
    let mut from = a;
    for k in 0..n {
        let to = if k + 1 == n { b } else { net.node(Domain::Hydraulic) };
        out.push(net.add(Hose::new(from, to, Meters::new(bore), Meters::new(piece), fluid)));
        for node in [from, to] {
            if node != Node::REFERENCE {
                net.add(Volume::new(node, CubicMeters::new(half_volume), fluid));
            }
        }
        from = to;
    }
    out
}
