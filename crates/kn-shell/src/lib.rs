//! The game's shell (plan, section 19.2: the game layer's base): what every run has whatever it shows.
//!
//! - [`boot`]: the main window and Bevy's plugins, silent runs without the audio device.
//! - [`StampPlugin`]: the build stamp, always on screen (plan, R14).
//! - [`OverlayPlugin`]: the performance overlay (plan, R9), F3, with lines other systems add ([`OverlayLines`]).
//! - [`ScenePlugin`]: phase 0's default scene.
//! - [`camera`]: the free-flying camera both labs use.
//! - [`draw`]: a solver shape as a mesh, flat meshes, metres as the renderer's single precision.
//! - [`text`]: readings spelt in the characters the interface's font has.
//!
//! It depends only on Bevy, `kn-geom` (the shapes it draws) and `memory-stats`.

pub mod boot;
pub mod camera;
pub mod draw;
mod overlay;
mod scene;
mod stamp;
pub mod text;

pub use overlay::{OverlayLines, OverlayPlugin};
pub use scene::ScenePlugin;
pub use stamp::StampPlugin;
