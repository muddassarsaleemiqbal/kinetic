//! A crawler track standing on the terrain's ground (`tracks.md` §4.2; `terrain.md` §5, §6.2 item 2; plan 1.14): its
//! road wheels' stations press the soil, sink into it and leave their rut, and the track pays to compact the ground
//! it runs onto.
//!
//! Each step every station asks the ground what lies under its cell of the run ([`kn_terrain::sample`]), a patch the
//! cell long and the shoes wide, and stands on it through the track's rows ([`super::Track`]):
//! - **Normal**: on soil a crush row, rigid until the soil yields at the load it carries at the station's depth `z`
//!   under the virgin ground ([`kn_terrain::virgin`]), `b l min(p(z), q_u)`, the station's cell `l` long of the track's
//!   plate `b` wide, `p(z) = (k_c / b + k_φ) zⁿ` Bekker's pressure–sinkage law and `q_u` the soil's bearing capacity
//!   (Bekker, *Introduction to Terrain-Vehicle Systems*, 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §4.1,
//!   the track as one plate `b` wide); its stroke the soil left over the bedrock. The soil is rigid-plastic, with no
//!   rebound (issue #109): Bekker's curve is the whole of the loading sinkage, so no elastic spring of the soil is put
//!   in series to sink it twice. On rock the station presses the surface elastically, as on any firm road.
//! - **Along, across**: the shoes' shear of the soil, Janosi and Hanamoto's law as Dahl's bristle (`super::soil`),
//!   their edge sunk by the station's depth under the virgin ground for the passive wedge, with the waves' damping
//!   at the soil's own elasticity where it is cited (`kn_terrain_soil::SoilParams::elastic`), none where it is not.
//! - **Compaction resistance**: one bounded row along the track's heading, holding the frame's travel up to the work
//!   of pressing the ground ahead of each station from its datum to that station's floor,
//!   `b k (z^(n+1) − s^(n+1)) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49, ch. 4) ([`kn_terrain::compaction_ahead`]),
//!   `s` the depth that ground already yielded. The front station meets virgin ground; the ones behind it run in its
//!   rut and pay only for what they press deeper, so the track pays Wong's `b k z₀^(n+1) / (n + 1)`. It acts at the
//!   stations' points weighted by their shares, so its moment pitches the frame as the front station's drag does.
//!
//! After the step each station presses its cell to the depth it reached, no deeper than the bedrock, and the ground
//! remembers the pressure it carried there ([`kn_terrain::remembered`]; Holm 1969, multi-pass): the rut lives in the
//! ground for the next pass, as a tyre's does (`crate::GroundTyre`).

mod press;
mod rut;
#[cfg(test)]
mod tests;

pub use press::GroundTrack;
