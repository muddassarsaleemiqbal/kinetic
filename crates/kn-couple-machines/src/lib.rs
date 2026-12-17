//! The coupling between the machines' crates and the multibody world (`docs/design/machines.md` §6.1). For now only
//! the smallest seam plan 1.17's cases need: a driveline's rows, ratio couplings and shaft drives put to a world's
//! hinges ([`DrivelineLink`]). The five-phase step, the engines', machines' and stores' links and the networks' ports
//! are plan 1.19's.
//!
//! It depends only on `kn-drivetrain`, `kn-physics`, `kn-math` and `kn-units`; its tests also on `kn-net-fluid`,
//! `kn-net-core` and `kn-couple`, for MECH-07's winch. No Bevy.

mod drivetrain_link;

pub use drivetrain_link::DrivelineLink;

#[cfg(test)]
mod tests;
