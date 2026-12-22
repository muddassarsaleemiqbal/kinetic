//! An engine's lubrication as a placed oil circuit in the network solver (`machines-engines.md` §5; issue #151): a
//! gear pump on the crank draws from the sump and delivers through the filter to the gallery, which the main and
//! big-end bearings leak back to the sump; a relief valve at the pump's outlet spills to the sump above its setting.
//! The gallery's pressure is what the engine runs its bearings on (`kn_engine::engine::Inputs::oil_pressure`), so a
//! clogged filter, a cut line or a cold start's thick oil reach the bearings through the circuit itself.
//!
//! - **Pump:** fixed displacement per crank radian (`kn_net_fluid::Pump`, Merritt §3.10), driven at the crank's speed.
//! - **Filter:** its media a laminar path (Darcy's law: the drop goes as the flow and the oil's viscosity), clean at
//!   `filter_drop` at the pump's flow at its rating, its open share falling as it clogs.
//! - **Bearings:** a laminar leak (`kn_net_fluid::Leak`) sized so that warm oil gives the engine's own pump law,
//!   `p = gain ω` (`kn_engine::friction::OilPump`), at every speed below the relief: the circuit agrees with the
//!   formula it replaces where the formula holds, and departs from it where the formula cannot see (a filter, a cut).
//! - **Cut:** an orifice from the gallery to the atmosphere, shut until a line is cut.

use kn_engine::friction::OilPump;
use kn_net_core::{Domain, Element, Handle, Network, Node};
use kn_net_fluid::{Fluid, Leak, Orifice, Pump, Relief, Tank, Volume};
use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Pascals, SquareMeters};

/// The pump's hydromechanical efficiency.
const EFFICIENCY: f64 = 0.85;
/// The fastest crank speed the relief is sized to pass the whole delivery at, rad/s (about 6,700 rpm).
const FASTEST: f64 = 700.0;

/// The sump's fill below which its pick-up's mouth comes out of the oil (estimate).
const MOUTH: f64 = 0.1;

/// How an engine's lubrication circuit is built.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LubeSpec {
    /// The pump's displacement per crank radian (its drive ratio folded in).
    pub displacement: CubicMetersPerRadian,
    /// The clean filter's drop at the pump's flow at `rated_speed`.
    pub filter_drop: Pascals,
    /// The crank speed the filter's drop is given at, rad/s.
    pub rated_speed: f64,
    /// The gallery's and lines' oil, whose stiffness the gallery's pressure rises against.
    pub gallery: CubicMeters,
    /// The sump's floor area, capacity and the oil in it.
    pub sump: (SquareMeters, CubicMeters, CubicMeters),
}

/// An engine's lubrication circuit laid in a network.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Lubrication {
    pump: Handle<Pump>,
    filter: Handle<Leak>,
    bearings: Handle<Leak>,
    cut: Handle<Orifice>,
    sump: Handle<Tank>,
    gallery: Node,
}

impl Lubrication {
    /// The circuit of `spec` for an engine whose own pump law is `pump`, passing `oil`, laid in `net`.
    pub fn lay(net: &mut Network<f64>, pump: &OilPump, spec: &LubeSpec, oil: Fluid) -> Self {
        let (sump_node, outlet, gallery) =
            (net.node(Domain::Hydraulic), net.node(Domain::Hydraulic), net.node(Domain::Hydraulic));
        let (floor, capacity, contents) = spec.sump;
        let sump = net.add(Tank::new(sump_node, floor, capacity, contents, oil));
        let d = spec.displacement.value();
        let relief = Pascals::new(pump.relief);
        let rated = Pascals::new(pump.gain * spec.rated_speed);
        let pump_h =
            net.add(Pump::new(sump_node, outlet, spec.displacement, EFFICIENCY, 0.0, relief, spec.rated_speed));
        net.add(Relief::new(outlet, sump_node, relief, CubicMetersPerSecond::new(d * FASTEST)));
        let flow = CubicMetersPerSecond::new(d * spec.rated_speed);
        let filter = net.add(Leak::new(outlet, gallery, flow, spec.filter_drop));
        net.add(Volume::new(gallery, spec.gallery, oil));
        // `Q = D ω` at `p = gain ω`: the bearings' conductance is `D / gain` with warm oil.
        let bearings = net.add(Leak::new(gallery, sump_node, flow, rated));
        let cut = net.add(Orifice::new(gallery, Node::REFERENCE, SquareMeters::ZERO, oil));
        Self { pump: pump_h, filter, bearings, cut, sump, gallery }
    }

    /// Drives the pump at the crank's speed `omega` (rad/s) and angle `angle`, and sets the oil's viscosity over its
    /// warm value (`kn_engine::engine::Engine::viscosity`), for the coming step.
    pub fn drive(&self, net: &mut Network<f64>, (omega, angle): (f64, f64), viscosity: f64) {
        // A pick-up out of the oil draws air: what the pump then moves of oil is the share of its mouth still under.
        let under = net.get(self.sump).map_or(0.0, |t| (t.fill() / MOUTH).min(1.0));
        if let Some(p) = net.get_mut(self.pump) {
            p.set_motion(omega * under, angle);
        }
        for leak in [self.filter, self.bearings] {
            if let Some(l) = net.get_mut(leak) {
                l.set_viscosity_ratio(viscosity);
            }
        }
    }

    /// Clogs the filter: `share` of its media blocked, 0 to 1.
    pub fn clog(&self, net: &mut Network<f64>, share: f64) {
        if let Some(l) = net.get_mut(self.filter) {
            l.set_open(1.0 - share);
        }
    }

    /// Cuts a line at the gallery, a hole of `area` to the atmosphere (zero mends it).
    pub fn cut(&self, net: &mut Network<f64>, area: SquareMeters) {
        if let Some(o) = net.get_mut(self.cut) {
            o.set_area(area);
        }
    }

    /// What runs out of a cut line, m³/s.
    #[must_use]
    pub fn spills(&self, net: &Network<f64>) -> f64 {
        net.get(self.cut).map_or(0.0, |o| o.flow().value())
    }

    /// Takes `volume` of oil out of the sump that the engine burnt or blew out past a turbocharger's seals
    /// (`kn_engine::engine::Outputs::oil_lost`); an empty one gives the pump none.
    pub fn lose(&self, net: &mut Network<f64>, volume: CubicMeters) {
        if let Some(t) = net.get_mut(self.sump) {
            let _ = t.take(volume);
        }
    }

    /// The gallery's pressure (gauge, Pa), for the engine's bearings.
    #[must_use]
    pub fn pressure(&self, net: &Network<f64>) -> f64 {
        net.potential(self.gallery)
    }

    /// The oil left in the sump.
    #[must_use]
    pub fn sump(&self, net: &Network<f64>) -> CubicMeters {
        net.get(self.sump).map_or(CubicMeters::new(0.0), Tank::contents)
    }
}

#[cfg(test)]
mod tests;
