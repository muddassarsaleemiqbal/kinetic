//! A crawler track standing on the terrain's ground (`tracks.md` §4.2; `terrain.md` §5, §6.2 item 2; plan 1.14): its
//! road wheels' stations press the soil, sink into it and leave their rut, and the track pays to compact the ground
//! it runs onto.
//!
//! Each step every station asks the ground what lies under its cell of the run ([`kn_terrain::sample`]), a patch the
//! cell long and the shoes wide, and stands on it through the track's rows ([`super::Track`]):
//! - **Normal**: the station's shoes are a rigid flat plate (Wong 2008, ch. 4) and the ground pushes them back along
//!   their face's normal (Johnson, *Contact Mechanics*, 1985, §5.2, the flat punch), the face resting on the highest
//!   ground under it ([`kn_terrain::ground_points`]): on a pit's edge the ground beside the pit, not its bottom
//!   (decisions §374). On soil the soil's own elasticity under its yield: a compliant row at the punch stiffness of
//!   the ground the face presses on the soil's elastic half-space, `2 a E / (1 − ν²)` (Johnson 1985, §3.8; the soil's
//!   `E`, `ν` from Das, `kn_terrain_soil::SoilParams::elastic`), carrying no more than the soil yields at: at each of
//!   the face's points that it presses, `min(p(z), q_u)` over its share `b l / 16` of the station's cell `l` long of
//!   the track's plate `b` wide, `p(z) = (k_c / b + k_φ) zⁿ` Bekker's pressure–sinkage law at the depth `z` the face
//!   has reached under that point's virgin ground and `q_u` the soil's bearing capacity at the depth the station
//!   stands under the walls of its rut, Terzaghi's surcharge `γ D N_q s_q` (decisions §372) (Bekker, *Introduction to
//!   Terrain-Vehicle Systems*, 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §4.1). The yield is read at the
//!   whole depth reached, the elastic press included, so the station sinks as far as Bekker's curve has it and no
//!   further. The elasticity sets each station's share of the frame's load; rigid until the soil yields, the shares
//!   on a rigid frame were any split under the caps (`docs/decisions.md` §358). Where the soil's elasticity is not
//!   cited the station stands rigid until it yields, a crush row with the soil over the bedrock its stroke (issue
//!   #109). On rock the station presses the surface elastically, as on any firm road.
//! - **Along, across**: the shoes' shear of the soil, Janosi and Hanamoto's law as Dahl's bristle (`super::soil`),
//!   their edge sunk by the station's depth under the virgin ground for the passive wedge, with the waves' damping
//!   at the soil's own elasticity where it is cited (`kn_terrain_soil::SoilParams::elastic`), none where it is not.
//!   A station clear of its ground shears nothing.
//! - **Compaction resistance**: one bounded row along the track's heading, holding the frame's travel up to the work
//!   of pressing the ground ahead of each station from its datum to that station's floor, the depth it pressed for
//!   good, `b k (z^(n+1) − s^(n+1)) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49, ch. 4)
//!   ([`kn_terrain::compaction_ahead`]), `s` the depth that ground already yielded. The front station meets virgin
//!   ground; the ones behind it run in its rut and pay only for what they press deeper, so the track pays Bekker's
//!   `b k z^(n+1) / (n + 1)` for the rut `z` it leaves; what its elastic press adds the soil gives back behind it. It
//!   acts at the stations' points weighted by their shares, so its moment pitches the frame as the front station's
//!   drag does. Parked, it holds the frame up to that work, as the ground ahead of a sunk machine does.
//!
//! After the step each station presses its cell to the depth it reached less its elastic press, no deeper than the
//! bedrock, the rut lying along its face, and each cell remembers the pressure it carried there, its depth read from
//! its own virgin ground ([`kn_terrain::remembered_each`]; Holm 1969, multi-pass): the rut lives in the ground for the
//! next pass, as a tyre's does (`crate::GroundTyre`).

mod press;
mod rest;
mod rut;
mod shoes;
#[cfg(test)]
mod tests;

pub use press::GroundTrack;
pub(super) use press::{Found, Probed, probe, shoe_query};
pub(super) use rut::{borne, commits, digs, left};
