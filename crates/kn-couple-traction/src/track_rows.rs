//! A crawler track on a machine's frame (`tracks.md` §2, §4.2; `tyres-tracks-rail.md` §4.2), its analytic belt's
//! rows on firm ground and on soil: each road wheel's station stands on the ground and drives its belt over it.
//!
//! The track's ground run is taken as equal cells, one a road wheel, each a station on the frame (the LOD tier's
//! stations, `tracks.md` §4.1). Per station and step:
//! - **Normal**: a compliant one-sided row along the ground's normal, the station's footprint pressing the surface as
//!   a rigid flat punch on an elastic half-space, `P = 2 a E* δ` (Johnson, *Contact Mechanics*, 1985, §3.8), `a` the
//!   radius of the circle of the footprint's area. The stations share the frame's load by the ground's elasticity, as
//!   a tyred vehicle's wheels share its weight by their carcasses: rigid supports on one rigid frame would leave all
//!   but three of them carrying nothing.
//! - **Along** and **across**: series rows paired on the shoes' friction circle, `μ N` with `μ` the shoe's Coulomb
//!   coefficient on a rigid surface (`kn_track::shoe::Plate`; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §4.2:
//!   the grousers add nothing on rock or paving). Each holds by the footprint's tangential stiffness on the half-space,
//!   Mindlin's `Q = 8 a G δ / (2 − ν)` (Mindlin, *J. Appl. Mech.* 16, 1949; Johnson 1985, §7.2), until the pair slides
//!   at its cap. The along row's rate is the shoe's slip over the ground: the frame's point's velocity along the
//!   track less the belt's, `v · t + r_s (ω_s − ω_f) · a`, with `r_s` the sprocket's pitch radius and `a` its axle;
//!   its force pushes the frame and turns the sprocket against its drive, as the belt carries it.
//! - **Hub**: one bounded row on the sprocket's hinge, its cap the travel brake's torque plus the running gear's
//!   internal resistance, Bekker's `W (222 + 3 V)` over the sprocket's radius (`kn_track::running`), acting between
//!   the sprocket and the frame, never against the ground.
//!
//! - **On soil** (a road whose point carries a [`crate::Soil`]): the along and across rows are the shoes' shear of the
//!   soil instead, Janosi and Hanamoto's law as a Dahl bristle in the series row's form, capped at the cell's
//!   Mohr–Coulomb strength (`soil`), and the normal row radiates into the soil as Lysmer's analog damper.
//!
//! After the step the stations' loads, forces, carried deflections, slip and sheared travel are read back as the next
//! step's state: the friction caps are the loads the last step found, as a tyre's are.
//!
//! On the terrain's ground ([`GroundTrack`]) the stations stand on the soil's plastic support instead, sink into it,
//! leave their rut and pay to compact the ground ahead (`ground`).
//!
//! The belt's own mass is the sprocket body's to carry (its reflected inertia, `tracks.md` §3.2). At full detail the belt
//! is its real links ([`LinkTrack`], `chain`), and [`Track::on_links`] is this tier as their reduced model.

mod chain;
mod crawler;
mod finish;
mod ground;
mod guides;
mod prepare;
mod soil;
#[cfg(test)]
mod tests;

pub use chain::{Chain, Link, LinkTrack, Mount, Roller, pin_drag};
pub use crawler::{Drum, Gear, Run, Track};
pub use ground::GroundTrack;
pub use guides::{End, Guides, Held, Wearing};
