//! A wheelset's rows on its rails (`tyres-tracks-rail.md` §4.2; `rail.md` §7): each wheel's Hertz normal and its two
//! creep rows, and the brake on its hinge.
//!
//! Each step the wheelset's cursor is rolled to stand under its centre, and the contact table at its lateral shift
//! gives each wheel's contact: where it touches, at what angle and on what radius (`kn_rail::table`). The body's own
//! height and roll against the table's rigid lift and roll give each wheel's approach to its rail.
//!
//! - **Normal:** a one-sided compliant row along the contact's normal, Hertz's load at that approach and its tangent
//!   stiffness, so the four wheels of a wagon share its weight by their approaches and none is dropped as redundant.
//! - **Creep:** along and across the contact's tangent plane, a pair of series rows on the friction circle at `μ(w) N`
//!   (Polach's friction at the last slip velocity): the patch's tangential stiffness with no slip (Mindlin) in series
//!   with Polach's secant creep damper. At rest the creep damper sticks and the patch's stiffness holds the wheel, so a
//!   braked wagon on a grade stands without creeping (`rail.md` §2.3, correction 23).
//! - **Brake:** the brake's torque as a bounded row on the hinge's coordinate, in the tree's block.
//!
//! Call [`Wheelset::prepare`] before each step and [`Wheelset::finish`] after it, as the tyre's and the track's rows.
//! - **Crossings and check rails:** across a crossing's gap the broken rail's wheel has no flange contact, a wheel
//!   whose flange passes the nose's gauge line there picks the nose ([`Wheelset::picked_nose`]), and a check rail
//!   holds the back of the other wheel's flange as a one-sided row (`crossing.rs`; `rail.md` §6.2).
//! - **Derailment:** a wheel past its flange's crest leaves its rails for good, and its wheelset runs on the sleepers
//!   ([`Wheelset::derailed`], `derail.rs`; `rail.md` §4.1).
//!
//! - **Flats:** a wheel locked while its train slides grinds a flat on its tread, which then lets its axle down and
//!   strikes the rail once a turn ([`Wheelset::flats`], [`Wheelset::blows`], `flats.rs`; `rail.md` §3.2).
//! - **Worn profiles:** its wheels go hollow where they run and steer harder for it, until a lathe turns them again
//!   ([`Wheelset::wear_profile`], [`Wheelset::profile`], `profile.rs`; `rail.md` §1.1).
//! - **The film on its rails:** where the network keeps its rail heads' water, leaves and sand, a wheelset grips by what
//!   lies under it and scrubs it, and a [`Sander`] lays sand before it (`heads.rs`; `rail.md` §3.1).
//! - **What drives it:** a [`Motored`] wheelset turns on an electrical network's motor through a gear, and a locomotive's
//!   [`SlipControl`] keeps its axles from running away (`motored.rs`; `rail.md` §3.1, §7).
//! - **What throws its switches:** a [`PointMachine`], by an electrical network's motor (`points.rs`; `rail.md` §6.2).
//! - **What it does to the track:** a rail pushed past what its fastenings hold stays pushed out, and a switch run
//!   through against its blades is bent; [`Wheelset::wear_track`], called after [`Wheelset::finish`], leaves both on
//!   the network (`spread.rs`, `blades.rs`; `rail.md` §4.2, §6.2). Without that call the track takes no harm.
//! - **Hot and cold rails:** a [`Welded`] edge buckles sideways in the heat, sooner under a train, and a rail of it breaks in the
//!   frost (`welded.rs`; `rail.md` §4.3).
//! - **Hot boxes:** a [`HotBox`]'s bearing fails, seizes and burns the axle off in its box (`hotbox.rs`; `rail.md` §4.5).

mod blades;
mod crossing;
mod derail;
mod finish;
mod flats;
mod heads;
mod hotbox;
mod joints;
mod motored;
mod points;
mod prepare;
mod profile;
mod spread;
#[cfg(test)]
mod tests;
mod together;
mod welded;
mod wheelset;

pub use heads::{Lubricator, Sander};
pub use hotbox::HotBox;
pub use motored::{Motored, SlipControl};
pub use points::PointMachine;
pub use welded::Welded;
pub use wheelset::{Axle, Rails, Wheelset};
