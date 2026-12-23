//! C3 (`tyres-tracks-rail.md` §6.1): a freight train through a yard ladder and an emergency stop on a grade.
//!
//! The track ([`yard`]) is a level approach, six turnouts in a row set for the straight route, and a run-out that
//! falls into a 1.5 % grade over a vertical curve. The train ([`consist`]) is two Co'Co' locomotives and forty
//! wagons on two-axle bogies ([`vehicle`]), every vehicle with a brake pipe, a distributor, an auxiliary and a
//! control reservoir and a brake cylinder per bogie, the pipes joined by hoses between the vehicles ([`brake`]). It
//! starts at 60 km/h before the ladder; once its last wheelset is on the grade, the driver's emergency valve vents the
//! pipe at the front, every distributor applies, and the train stops and stands on its brakes.

pub mod air;
pub mod brake;
pub mod consist;
pub mod measure;
pub mod profile;
pub mod vehicle;
pub mod yard;

pub use consist::{Reading, Train};

#[cfg(test)]
mod tests;
