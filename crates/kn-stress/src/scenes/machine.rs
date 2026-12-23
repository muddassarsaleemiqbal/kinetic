//! A: the monster machine (plan, section 17.2, item 1), a six-axle all-terrain crane of about 250 moving parts, every
//! actuator driven through its hydraulic network, every body a part such a crane has:
//!
//! - a carrier on six axle lines, each hung from a bracket under the frame, its wheels on independent hydropneumatic
//!   suspension (`axles`) and steered by a cylinder through a relay lever and tie rods (`steering`), set up on four
//!   outriggers, each a two-stage telescopic beam, a jack and a pad on a ball joint (`outriggers`);
//! - a superstructure on a slewing ring, turned by a hydraulic motor's pinion through a gear coupling, its
//!   counterweight on a lifting cylinder and its cab tilting on another (`superstructure`);
//! - a six-section telescopic boom (five sliders, each its cylinder) luffed by two pinned cylinders (loops);
//! - a main winch whose rope runs over the boom-tip sheave and in two falls through the hook block's sheave to a dead
//!   end under the head (`hook`), the hook on its swivel carrying a slung load on four chain slings (three close
//!   loops); an auxiliary winch over its own sheave with an overhaul ball: each rope is straight spans between its
//!   drum, sheaves and end (`kn-rope`), a row a span in the machine's solve;
//! - a 45 m fly jib at the boom's head: a crossed-laced lattice of 480 steel tubes welded at their nodes (`jib.rs`);
//! - the network: a battery, a soft-starting chopper and two DC motors on shafts driving four pumps, each feeding a
//!   stack of open-centre valves in series, hoses in segments with their oil's compressibility, and every cylinder
//!   and motor.
//!
//! At scale 1 it has 29 working cylinders and two winches (the gate's limits are 30 and 10). Scaled `k` times, its
//! carrier has `6 k` axle lines, as a modular carrier grows: the A-monster tier's measure (decisions §26–§27).

mod axles;
mod frame;
mod hook;
mod jib;
mod oil;
mod outriggers;
mod run;
mod spec;
mod steering;
mod superstructure;
mod winches;

pub(crate) use frame::{pinned, pinned_mass, seal_friction};
pub(crate) use oil::supply;
pub(crate) use run::{Machine, Worked, coupled_world, coupled_world_with, single};
pub(crate) use spec::{Act, Drive};

#[cfg(test)]
mod tests;
