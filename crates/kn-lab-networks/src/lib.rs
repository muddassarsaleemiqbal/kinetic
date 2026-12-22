//! The networks lab: the one network solver (`kn-net`) on four benches in a multibody world of its own, each
//! network coupled to real shafts and sliders (`docs/decisions.md`, entry 4).
//!
//! - **12 V:** a battery, switch, blade fuse, lamp and a DC motor turning a flywheel; a heater switch overloads the
//!   supply and the fuse opens by its curve.
//! - **Three-phase:** a DC drive turns a generator through a shaft; a breaker, a Dyn11 transformer, cables and
//!   three lamp banks; a fault trips the breaker by its curve and the lights go out.
//! - **Hydraulics:** an electric motor turns a pump through a coupling; a 4/3 valve worked by keys feeds a
//!   cylinder lifting a hinged boom with its load; at the stop the relief valve opens.
//! - **Fuel and coolant:** a fuel pump feeds a burner that heats a coolant loop; the loop's thermostat opens to
//!   its radiator once the coolant is warm.
//!
//! **V** shows the flow view: bodies go translucent, cables carry pulses at a speed set by their current and
//! hoses carry particles at the liquid's own speed, coloured by what they carry, and overloaded conductors glow.
//! Hovering over a part reads its values. Every figure and every movement is the solver's.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-flowview`, `kn-couple`,
//! `kn-net`, `kn-physics`, `kn-math`, `kn-units` and `libm`.

mod bench;
mod benches;
mod flow;
mod hover;
mod hud;
mod kit;
mod legend;
mod look;
mod plugin;
mod scenes;

pub use benches::benches;
pub use plugin::NetworksLabPlugin;
