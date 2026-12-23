//! C2's dozer (`tyres-tracks-rail.md` §6.1): T3's push (`terrain.md` §7.1) by a 40 t crawler dozer that stands and
//! drives on its own tracks. Where T3's rig stood on shoes and was carried by ideal rows, this one's hull rides on two
//! tracks of eight road-wheel stations on the terrain's ground (`kn_couple_traction::GroundTrack`): the stations sink
//! on Bekker's curve under the soil's elasticity, shear the soil with their grousers, leave their ruts and pay the
//! compaction ahead. A stiff hydraulic motor drives each rear sprocket toward the rate the operator asks of it
//! ([`route`]); the machine steers by skidding, the inner track slower. Its blade (`kn_couple_terrain::Blade`) pushes
//! T3's 50 m³ heap of loam and gravel 40 m across T3's rolling ground, then the dozer backs off, goes round the heap
//! and pushes it back; `k` dozers in lanes 24 m apart at scale `k`.

mod cab;
mod guide;
mod lift;
pub mod machine;
pub mod measure;
pub mod route;

pub use cab::{Cabs, Gauge, Hands};
pub use guide::{Beam, Guided};
pub(crate) use machine::dozer;
pub use machine::{Dozer, Reading, Scene, scene};

#[cfg(test)]
mod tests;
