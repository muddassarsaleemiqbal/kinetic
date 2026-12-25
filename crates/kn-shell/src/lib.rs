//! The game's shell (plan, section 19.2: the game layer's base): what every run has whatever it shows.
//!
//! - [`boot`]: the main window and Bevy's plugins, silent runs without the audio device.
//! - [`StampPlugin`]: the build stamp, always on screen (plan, R14).
//! - [`OverlayPlugin`]: the performance overlay (plan, R9), F3, with lines other systems add ([`OverlayLines`]); F4
//!   clears every panel off the picture.
//! - [`ScenePlugin`]: phase 0's default scene.
//! - [`LabPlugin`]: what every lab has: the [`Stage`] its things are [`Placed`] on, the beats its world goes on in and
//!   the blending between them ([`beat`]), and `Space` to hold it, `,` and `.` to slow it.
//! - [`cast`]: the one owner of the bodies a lab draws ([`Cast`]).
//! - [`crawler`]: a crawler's tracks going round, which have no bodies of their own.
//! - [`camera`]: the free-flying camera the labs use.
//! - [`draw`]: a solver shape as a mesh, flat meshes, metres as the renderer's single precision.
//! - [`haze`]: dust, smoke and spray hanging in the air ([`Haze`]).
//! - [`text`]: readings spelt in the characters the interface's font has.
//! - [`tip`]: point and read: the ray under the pointer and a reading beside it.
//! - [`works`]: cranks, rods and pistons, belts, shafts, rams and ropes as shapes that move by their solver's own angles.
//!
//! It depends only on Bevy, `kn-math`, `kn-units`, `kn-geom`, `kn-body` and `kn-dust` (the shapes and the dust it draws and where), `libm`, `kn-agent` (the labs'
//! list, [`Bench`]) and `memory-stats`.

pub mod beat;
pub mod boot;
pub mod camera;
pub mod cast;
pub mod crawler;
pub mod daylight;
pub mod draw;
pub mod haze;
mod hide;
mod hold;
mod lab;
pub mod land;
pub mod line;
mod overlay;
mod scene;
mod slim;
mod stage;
mod stamp;
pub mod text;
pub mod tip;
pub mod works;

pub use beat::{BEAT, Before, Leap, Moment};
pub use boot::Steady;
pub use cast::{Actor, Cast, Dress, Once, Paint, Roll, Wardrobe, swept};
pub use haze::{Haze, SMOKE, Wisp};
pub use kn_agent::{Bench, round};
pub use lab::LabPlugin;
pub use overlay::{OverlayLines, OverlayPlugin};
pub use scene::ScenePlugin;
pub use slim::{Slim, pixel};
pub use stage::{Placed, Stage};
pub use stamp::StampPlugin;
