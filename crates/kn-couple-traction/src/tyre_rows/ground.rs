//! A tyre on ground that gives way under it: the terrain-coupled tyre (`tyres.md` §5.2; plan 1.14;
//! `docs/decisions.md` §348).
//!
//! Each step the tyre asks the ground what lies under its patch ([`kn_terrain::sample`]) and stands on it through its
//! own rows ([`super::Tyre`]) and one more:
//! - **Normal**: the gas spring in series with the soil, which is rigid-plastic (the springing back
//!   left out is 1 to 2 mm where it was measured but in a bog, decisions §778): the spring's row, capped at the load the soil carries at the depth the tyre stands under
//!   the virgin ground (`support`). That is the elastoplastic ground row of `terrain.md` §6.2.2 with the tyre's own
//!   spring for its elastic part, so no Bekker tangent is ever taken (`tyres.md` §5.2 item 0). Wong's two modes
//!   follow from it (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5.2): while the soil at the tyre's depth
//!   carries less than its ground pressure `p_g` the tyre is the stiffer and sinks, round, until the soil under
//!   Bekker's rigid wheel carries its load; once the soil carries `p_g` it holds whatever the tyre puts on it, and the
//!   tyre flattens on it instead. So the tyre sinks to the lesser of the rigid wheel's sinkage and `z(p_g)`, Wong's
//!   criterion between the modes.
//! - **Along, across, turn**: the tread's shear on the soil, Janosi's thrust–slip curve over the contact
//!   (`super::soil`).
//! - **Compaction resistance**: a bounded row along the heading at the wheel's centre, holding the wheel's travel up
//!   to the work of pressing the ground ahead from its datum to the tyre's floor, `b k (z^(n+1) − s^(n+1)) / (n + 1)`
//!   (Bekker 1956; Wong 2008, eq. 2.49), `s` the depth that ground already yielded
//!   ([`kn_terrain::compaction_ahead`]), so a tyre in its leader's rut pays only for what it presses deeper.
//!
//! - **Kerbs and ledges** of hard ground: the tyre climbs them as its contour meets them, and a wall stops it (`ledge`).
//! - **A rut's walls**: the one it is pushed towards holds it by the wedge of bank it would have to shove up (`walls`).
//! - **Snow**: the weather's cover ahead adds the work of packing it to that row (`snow`), and lies packed behind.
//!
//! - **Far away** it looks at the soil once and presses nothing into it (`far`).
//!
//! After the step, where the soil yielded under it, the tyre commits its rut: its patch is pressed to the tyre's
//! deflected bottom, the depth past its carcass's own deflection under the load the soil carried, and each cell
//! remembers the virgin pressure at the depth reached ([`kn_terrain::remembered`]). So the sinkage lives in the ground:
//! the next step stands the tyre on its rut's floor, and the next tyre in the rut finds the floor and its memory (Holm
//! 1969, multi-pass).

mod climb;
mod clods;
#[cfg(test)]
mod damped;
mod far;
#[cfg(test)]
mod kerb;
mod lanes;
mod ledge;
mod press;
mod rut;
mod snow;
mod support;
#[cfg(test)]
mod tests;
mod walls;

pub use clods::Clods;
pub use press::GroundTyre;
