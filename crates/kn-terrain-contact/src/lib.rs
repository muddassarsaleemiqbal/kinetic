//! The contact seam (`terrain.md` §3.3, §3.4, §5; plan 1.09): what a wheel, track shoe, pad or foot asks the ground
//! ([`PatchQuery`]), what the ground answers ([`PatchSample`]) and what the contact leaves behind ([`PatchCommit`]),
//! with the laws a contact model uses between them: Hegedus–Bekker bulldozing, Holm's multi-pass reloading, Lyasko's
//! slip-sinkage and the grouser's side shear.

mod bulldoze;
mod multipass;
mod patch;
mod slip;

pub use bulldoze::{bulldozing, passive_coefficients};
pub use multipass::{HOLM_RELOAD, reloaded_preconsolidation};
pub use patch::{
    BearingLocal, BekkerLocal, ContactOwner, MAX_SAMPLES, PatchCommit, PatchQuery, PatchSample, ShearLocal,
    SurfaceClass, SurfaceTexture,
};
pub use slip::{EXCAVATION_RATE, SLIP_CAP, excavation_limit, grouser_side_shear, slip_sinkage, slip_sinkage_k};
