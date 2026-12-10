//! The flow view (plan, section 13.2: the networks lab's V view, and later the game's): conductors drawn as tubes
//! whose procedural pattern travels at the conductor's own flow, coloured by what they carry ([`Carrier`]),
//! brightened by voltage or pressure, glowing past their rating and tinted by temperature ([`heat_colour`]).
//!
//! - [`FlowMaterial`] and its shader (`flow.wesl`, embedded), registered by [`FlowViewPlugin`].
//! - [`tube`]: a conductor's swept tube mesh along a smooth curve, its u the arc length in metres.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell` (drawing helpers), `kn-math`
//! and `libm`: nothing of the solvers, so it knows conductors only by what the caller tells it.

mod carrier;
mod heat;
mod material;
mod plugin;
pub mod tube;

pub use carrier::Carrier;
pub use heat::heat_colour;
pub use material::FlowMaterial;
pub use plugin::FlowViewPlugin;
