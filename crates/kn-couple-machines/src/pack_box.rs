//! A battery's box out of doors (`weather-radiation.md` §3.3's parked machine): the pack gives its heat to the box and its cells stand in what the box makes of
//! the sun, the sky and the wind, which work on its panels (`kn_couple_weather::Soaked` puts them there).
//!
//! What the cells make of that is theirs: in a frost they hold less, sag the more and must not be charged under 0 °C, and in the sun they age by the
//! heat ([`kn_storage::lithium`]).

use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_heat::{HeatCapacity, HeatSource};
use kn_storage::pack::Pack;
use kn_units::{JoulesPerKelvin, Kelvin, Seconds};

/// A box round a pack.
pub struct PackBox {
    /// Its heat network, for the panels round it.
    pub heat: Network<f64>,
    node: Node,
    walls: Handle<HeatCapacity>,
    gives: Handle<HeatSource>,
}

impl PackBox {
    /// A box whose steel and air take `capacity` a kelvin, at `start`.
    #[must_use]
    pub fn new(capacity: JoulesPerKelvin, start: Kelvin) -> Self {
        let mut heat = Network::<f64>::default();
        let node = heat.node(Domain::Thermal);
        let walls = heat.add(HeatCapacity::new(node, capacity, start));
        let gives = heat.add(HeatSource::new(node));
        Self { heat, node, walls, gives }
    }

    /// Its walls' and its air's node on its heat network.
    #[must_use]
    pub const fn node(&self) -> Node {
        self.node
    }

    /// How warm it is inside.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        self.heat.get(self.walls).map_or(Kelvin::STANDARD_AMBIENT, HeatCapacity::temperature)
    }

    /// `dt` with `pack` in it, after the pack's own step. Says whether its heat's solve settled.
    pub fn step(&mut self, pack: &mut Pack, dt: Seconds) -> bool {
        if let Some(g) = self.heat.get_mut(self.gives) {
            g.power = pack.to_coolant();
        }
        let settled = self.heat.step(dt).is_ok_and(|r| r.converged);
        pack.thermal_mut().coolant = self.temperature();
        settled
    }
}
