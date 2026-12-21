//! What a far vehicle shows (`lod-systems.md` §4): the renderer and the sound read one snapshot of its state at
//! 60 Hz whatever its tier, its pose between the coarser tiers' steps from a cubic Hermite through the last two, or
//! carried on from the last with its velocity and acceleration, so a tier change behind a mesh cross-fade moves
//! nothing on screen.

mod track;

pub use track::{Keyframe, Pose, Track};
