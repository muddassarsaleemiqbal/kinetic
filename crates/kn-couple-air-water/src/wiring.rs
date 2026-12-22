//! Current a wading machine's electrics leak (`air-water-hydro.md` §7): each box of live parts on a body, a battery's tray, a fuse
//! box, a connector, stands where the body has it; water over its foot gets in past its IP rating
//! ([`kn_net_protection::Enclosure`]), and once its live parts are under they pass current to the chassis by the water's
//! conductivity, the sea's a hundred times a river's. The leak is a resistance on the machine's own network, so its battery
//! runs down and its fuses see it.

use kn_math::DVec3;
use kn_net_core::{Handle, Network};
use kn_net_dc::Resistor;
use kn_net_protection::{Enclosure, Wet};
use kn_physics::{BodyId, World};
use kn_units::{Meters, Ohms, Seconds, Siemens};

/// The least a dry box passes, S: a tester's 1 TΩ.
const DRY: f64 = 1e-12;

/// A box of live parts on a body, and its leak on the machine's network.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Wiring {
    /// The body it is on.
    pub body: BodyId,
    /// Its foot, the body's axes about its centre of mass.
    pub at: DVec3,
    /// The box.
    pub enclosure: Enclosure,
    /// What its live parts leak to the chassis, on the network.
    pub leak: Handle<Resistor>,
}

impl Wiring {
    /// `dt` passes over it, the water's surface at a point `water(p)` and its conductivity, S/m, in rain and drying as `wet`
    /// has them: what it leaks is set on `net`. `None`, doing nothing, for a body the world does not have.
    pub fn wade(
        &mut self,
        world: &World,
        water: impl Fn(DVec3) -> (Meters, f64),
        wet: &Wet,
        dt: Seconds,
        net: &mut Network<f64>,
    ) -> Option<Siemens> {
        let pose = world.pose(self.body)?;
        let foot = pose.position + pose.rotation * self.at;
        let (surface, conductivity) = water(foot);
        self.enclosure.step(&Wet { depth: Meters::new(surface.value() - foot.y), ..*wet }, dt);
        let through = self.enclosure.leak(conductivity);
        if let Some(leak) = net.get_mut(self.leak) {
            leak.set_resistance(Ohms::new(1.0 / through.value().max(DRY)));
        }
        Some(through)
    }
}

#[cfg(test)]
mod tests;
