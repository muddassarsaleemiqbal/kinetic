//! Wheel flats from locked slides (`rail.md` §3.2).
//!
//! A wheel locked while the train slides grinds a flat chord into its tread. The steel worn away follows Archard's law
//! (Archard, *J. Appl. Phys.* 24, 1953): volume `V = k F s / H` for normal force `F`, sliding distance `s`, hardness `H`
//! and wear coefficient `k`. The flat is the circular segment cut off by its chord `L`, across the tread's width `w`, so
//! it grows as the segment's area reaches `V / w`; for a short chord that area is `L³ / (12 r)`, which is why the chord
//! grows as the cube root of the sliding energy. Its depth is the sagitta `r − √(r² − L²/4) ≈ L²/(8r)`, and as the wheel
//! turns it lets the axle down and strikes its rail, once per revolution (`roll`).

mod roll;
#[cfg(test)]
mod tests;
mod wear;

pub use roll::Stand;
pub use wear::{Flat, archard};
