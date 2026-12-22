//! The rigid contact geometry of a wheelset on its rails (`rail.md` §1.1).
//!
//! For each lateral shift `y` of the wheelset over the track, the wheelset's lift and roll are found at which both
//! wheels touch their rails with no gap and no overlap, the rigid-profile method of Wickens (*Fundamentals of Rail
//! Vehicle Dynamics*, 2003, §2.3) and Iwnicki (*Handbook of Railway Vehicle Dynamics*, 2006, ch. 4). Each wheel's
//! contact is where its section comes nearest its rail; a second, separate place of near contact (the flange beside
//! the tread) is kept with its gap, so two-point contact shows where that gap closes. From each contact come the
//! contact angle, the rolling radius and the relative curvature across the rail, which Hertz needs.
//!
//! The table is built once for a pair of profiles at load time, 128 shifts over ±15 mm, and read by linear
//! interpolation: across the jump where the contact leaps from tread to flange a cubic would overshoot, and at 0.24 mm
//! spacing linear is within the profiles' own sampling. The equivalent conicity follows from the rolling radius
//! difference by harmonic linearisation (EN 15302:2021; Wickens §2.6).

mod leap;
mod lookup;
mod side;
mod solve;
#[cfg(test)]
mod tests;
mod zones;

pub(crate) use side::usize_of as index;

pub use lookup::ContactTable;
pub use solve::{Contact, Entry, Pair, Seat, Second};
