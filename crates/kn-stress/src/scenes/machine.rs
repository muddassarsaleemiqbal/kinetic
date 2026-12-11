//! A: the monster machine (plan, section 17.2, item 1). A crane-scale machine of about a thousand bodies, every
//! actuator driven through its hydraulic network:
//!
//! - a carrier on six axle lines of independent hydropneumatic suspension (`axles`), set up on four outriggers, each
//!   a beam on a cylinder and a jack on a cylinder;
//! - a superstructure on a slewing ring, turned by a hydraulic motor's pinion through a gear coupling;
//! - a six-section telescopic boom (five sliders, each its cylinder) luffed by two pinned cylinders (loops);
//! - a main winch whose rope runs over the boom-tip sheave to a hook block with a slung load on four chain slings
//!   (three close loops), an auxiliary winch over its own sheave, and tag winches: each rope is straight spans between its drum,
//!   sheave and hook (`kn-rope`), a row a span in the machine's solve;
//! - knuckle arms, each four pinned cylinders (loops) and a telescopic tip;
//! - a 45 m fly jib at the boom's head: a crossed-laced lattice of 480 steel tubes welded at their nodes (`jib.rs`);
//! - the network: a battery, a soft-starting chopper and two DC motors on shafts driving four pumps, each feeding a
//!   stack of tandem-centre valves in series, hoses in segments with their oil's compressibility, and every
//!   cylinder and motor.
//!
//! Scaled `k` times, it has `k` times the tag winches and knuckle arms on a carrier long enough to hold them.

mod arms;
mod axles;
mod frame;
mod jib;
mod oil;
mod run;
mod spec;
mod winches;

pub(crate) use oil::supply;
pub(crate) use run::{Worked, coupled_world, single};

#[cfg(test)]
mod tests;
