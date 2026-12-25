//! Articulations (plan, section 19.2: solvers, physics): trees of links joined by joints, in reduced (joint)
//! coordinates.
//!
//! Every dynamic body belongs to exactly one tree. A lone body is a one-link tree with a free-floating root; a
//! body joined to the world or to another tree's link becomes a link of that tree. The forward dynamics is
//! Featherstone's articulated-body algorithm (*Rigid Body Dynamics Algorithms*, Springer 2008, table 7.1) in
//! absolute coordinates, integrated by fourth-order Runge-Kutta-Munthe-Kaas (`rk4`); the same algorithm's
//! quantities give each joint's transmitted force (`f = Iᴬ a + pᴬ`, RBDA section 7.3) and the tree's response to an
//! impulse (Mirtich, *Impulse-based Dynamic Simulation of Rigid Body Systems*, PhD thesis, UC Berkeley 1996,
//! chapter 4). Joints are described by [`JointDesc`] and kept as [`JointEntry`] records.
//!
//! It depends only on `kn-units`, `kn-math`, `kn-body` and `kn-structure`. No Bevy.

mod closed;
mod cluster;
mod composite;
mod dynamics;
mod entry;
mod external;
mod flat;
mod joint;
mod kinematics;
mod lean;
mod meeting;
mod momentum;
mod mounts;
mod omega;
mod reshape;
mod response;
mod rest;
mod rigid;
mod rk4;
mod slide;
mod sparse;
mod spin;
mod sprung;
mod stiff;
mod transmitted;
mod tree;

pub use closed::{TURN_SHARE, Totals};
pub use composite::{Load, Rider};
pub use dynamics::{u_mul, ut};
pub use entry::{Compliant, CouplingEntry, JointEntry, JointPlace, drives};
pub use external::{Coulomb, ExternalEntry, ExternalKind, ExternalSide};
pub use joint::{Bushing, Compliance, Drive, Effort, JointDesc, JointFriction, JointKind, JointMotion, Snubber};
pub use kinematics::Placed;
pub use kn_structure::Member;
pub use mounts::{Mount, MountLoad, Mounting, loads as mount_loads};
pub use reshape::Stance;
pub use response::Source;
pub use rest::{
    SLEEP_RANGE, SLEEP_SPEED, WINDOW, WINDOW_SPEED, excursion, fastest_point, in_strict_range, renew, sleep, speed,
};
pub use rigid::{FreeMotion, Rigid, free_motion, spin_held};
pub use rk4::Smooth;
pub use slide::Slide;
pub use sprung::Kept;
pub use stiff::{MAX_TURN, own_inertia};
pub use tree::{Held, HeldRow, JointPos, Link, LinkDynamics, Parent, RigidPart, RootStage, Stage, Tree, world_inertia};
