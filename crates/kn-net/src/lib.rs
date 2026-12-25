//! Kinetic's one network solver (plan, section 5.2), as one crate: the facade over the networks layer's crates
//! (plan, section 19.2).
//!
//! The solver itself, its elements' interface and the mechanical ports are `kn-net-core`'s, re-exported here at
//! the root. Each flow domain is its own crate, re-exported as a module: [`dc`] (battery, resistor, switch, cable,
//! lamp, fuse, chopper, DC motor), [`ac`] (generator, line, transformer, loads, fault, breaker), [`fluid`] (pump,
//! tank, hose, orifice, relief, check and directional valves, cylinder, telescopic ram, volume, burner) and [`heat`] (heat
//! capacity, conductance, convection, source, coolant transport), with what control panels decide in [`control`] and [`protection`]'s time-current laws shared
//! by fuses and breakers. A change inside one domain rebuilds that domain, this facade and their dependants only.
//!
//! It depends only on the networks layer's crates. No Bevy.

pub use kn_net_ac as ac;
pub use kn_net_control as control;
pub use kn_net_core::{
    Branch, Ctx, Domain, Element, Handle, Limit, Network, Node, Norton, NortonEquivalent, PortDrive, PortKind,
    PortMotion, PortRates, Report, Scalar, Settings, SolveError, Store,
};
pub use kn_net_dc as dc;
pub use kn_net_fluid as fluid;
pub use kn_net_heat as heat;
pub use kn_net_protection as protection;
