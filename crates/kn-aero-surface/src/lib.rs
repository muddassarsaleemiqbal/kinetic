//! Aerodynamics of built shapes (`docs/design/air-water-aero.md`; plan 1.21): the forces the air puts on what the
//! builder made, from its own surfaces, with no drag or lift coefficient typed in for a vehicle.
//!
//! - [`section`]: an airfoil section's lift, drag and moment at any angle, attached flow to 360° (Viterna–Corrigan).
//! - [`wing`]: a lifting surface as spanwise strips solved by the nonlinear lifting line each step.
//! - [`lag`]: how long a section's lift takes to follow its angle (Wagner), which flutter turns on.
//! - [`flap`]: a hinged flap's lift and moment increments and its hinge moment, by thin-airfoil theory.
//! - [`flex`]: a wing that bends and twists on its spar, and flutters past the speed where the two feed each other.
//! - [`ice`]: leading-edge ice, how fast it grows and what it does to the section.
//! - [`panel`]: a built shape's skin panels, rods and square bars, loaded by pressure, base suction, skin friction and
//!   the square bar's galloping cross force.
//! - [`occlusion`]: how much of each panel the air reaches from each of 26 directions, so hidden parts feel no wind.
//! - [`underbody`]: a vehicle's floor over the road, the channel between them and its diffuser.
//!
//! The crate is the air's forces alone: no bodies, no world (`airwater` group). A caller gives each strip or panel
//! the air's velocity relative to it, the density and the speed of sound, and gets forces and moments back.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game. The §7.1
//! validation cases are tests beside the models they check.

pub mod flap;
pub mod flex;
pub mod ice;
pub mod lag;
pub mod occlusion;
pub mod panel;
pub mod section;
pub mod underbody;
pub mod wing;

pub use flap::{Flap, Rates, Tab};
pub use flex::{Flex, Root, Spar};
pub use ice::{Ice, Icing, LeadingEdge};
pub use lag::Lag;
pub use occlusion::Occlusion;
pub use panel::{Cylinder, Flow, Lattice, Panel, Prism, Shape, Slopes, Wrench};
pub use section::{Coefficients, Section};
pub use underbody::{Floor, Over};
pub use wing::{Axes, Factors, Pull, Strip, Sway, Wing, WingLoads};
