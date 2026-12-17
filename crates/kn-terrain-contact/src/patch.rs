//! The three structs of the seam (`terrain.md` §5.1, §5.2).

mod seam;

pub use seam::{
    BearingLocal, BekkerLocal, ContactOwner, MAX_SAMPLES, PatchCommit, PatchQuery, PatchSample, ShearLocal,
    SurfaceClass, SurfaceTexture,
};
