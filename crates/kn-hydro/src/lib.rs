//! Hydrodynamics of built hulls (`docs/design/air-water-hydro.md` §3–§5; plan 1.23): the forces water puts on what
//! the builder made, from its own closed shell, with no float points or draft typed in for a boat.
//!
//! - [`mesh`]: a closed, outward-wound triangle shell in body axes, the hull as the water sees it.
//! - [`wet`]: the shell clipped at the free surface each step, its hydrostatic pressure integrated exactly over the
//!   wetted triangles: buoyancy, the righting moment, the displaced volume and its centre, and the wetted area.
//! - [`drag`]: any shell's form drag and friction in moving water, a drifting hull's cross-flow drag with them.
//! - [`gland`]: a packed gland round a screw's shaft: its drip, its rubbing, and what nipping it dry does.
//! - [`planing`]: Savitsky's lift, centre of pressure, trim and resistance of a planing bottom.
//! - [`propeller`]: a Wageningen B-series screw's thrust and torque, with back cavitation and ventilation.
//! - [`radiation`]: the hull's wave radiation damping in heave and pitch from its own sections, and its Cummins memory
//!   as one second-order filter per motion.
//! - [`resist`]: a displacement hull's calm-water resistance from its particulars: ITTC 1957 friction and Holtrop &
//!   Mennen's form factor and wave-making hump.
//! - [`slam`]: Wagner's slamming pressure on each panel as it strikes the water.
//! - [`squat`]: how shallow water draws a hull down and holds it back.
//! - [`strip`]: the hull's infinite-frequency added mass by strip theory, from Lewis forms fitted to its own sections.
//! - [`wake`]: a moving hull's Kelvin wake as a ring buffer of wave packets, felt by every other hull.
//! - [`waterjet`]: a waterjet's momentum thrust, and its pump's flow, torque and cavitation.
//!
//! The crate is the water's forces alone: no bodies, no world (`airwater` group). A caller gives the shell's pose and
//! the water's surface height and density, and gets forces and moments back.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game. The §9.1
//! validation cases are tests beside the models they check.

pub mod drag;
pub mod drogue;
pub mod foil;
pub mod gland;
pub mod mesh;
pub mod mooring;
pub mod planing;
pub mod propeller;
pub mod radiation;
pub mod resist;
pub mod slam;
pub mod squat;
pub mod strip;
pub mod wake;
pub mod waterjet;
pub mod wet;

pub use drag::{Drag, drag, drag_at};
pub use drogue::{Drogue, Streamed};
pub use foil::{Carries, Foil, Run};
pub use mesh::{HydroMesh, MeshError};
pub use mooring::{Hangs, Holds, Kind, Mooring, Seabed, Snubber, Tackle, hangs};
pub use planing::{Bottom, Equilibrium, Planing, Sheet};
pub use propeller::{BSeries, Ducted, Immersion, Loads, Pitting, Screw};
pub use radiation::{Kernel, Memory, Radiation, radiation};
pub use resist::{Behind, Fouling, Hull, Water, behind};
pub use slam::{Impact, Slamming};
pub use squat::Squat;
pub use strip::{AddedMass, End, added_mass, ends, spread, waterline};
pub use wake::{Wake, WakeSample};
pub use wet::{Placed, Wetted, wet, wet_at};
