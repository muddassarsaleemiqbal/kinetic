//! The world: bodies, joints and couplings, stepped by one solver.
//!
//! Each step runs `substeps` substeps. A substep integrates every awake tree's velocities by the articulated-body
//! algorithm, solves the contact, limit, loop and coupling constraints by soft projected Gauss-Seidel (Catto,
//! "Solver2D", 2024: a soft step with relaxation), integrates positions, and relaxes. The last substep's
//! constraint impulses feed the joint-load readout. Collision detection runs once a step with a speculative margin.
//!
//! Nothing outside the solver writes a body's state except [`World::teleport`], which resets every history that
//! depends on it.

mod absorb;
mod active;
mod added;
mod anchors;
mod apart;
mod api;
mod asked;
mod bearing;
mod brake;
mod breaks;
mod cargo;
mod closing;
mod compliant;
mod composite;
mod damping;
mod detect;
mod driven;
mod edit;
mod export;
mod external;
mod folding;
mod given;
mod grow;
mod hold_at;
mod impact;
mod islands;
mod kicks;
mod launch;
mod layers;
mod let_go;
mod loaded;
mod lock;
mod loops;
mod loosened;
mod machine;
mod mounted;
mod notes;
mod now;
mod overlap;
mod pace;
mod paced;
mod parting;
mod payload;
mod pool;
mod pushes;
mod readout;
mod reload;
mod reshape;
mod retake;
mod rope_nodes;
mod ropes;
mod save;
mod shares;
mod sight;
mod sleep;
mod slots;
mod spin;
mod state;
mod step;
mod struck;
mod swap;
mod swing;
mod topology;
mod touches;
mod walls;
mod welded;
mod yielding;

pub use absorb::{AbsorbError, Absorbed, Extent};
pub use added::AddedInertia;
pub use api::{BodyDesc, BodyKind, CouplingDesc};
pub use bearing::PlainBearing;
#[cfg(test)]
pub(crate) use breaks::BREAKS_A_STEP;
pub use cargo::{Cargo, CargoCounts};
pub use compliant::MOST_ROW_JOINTS;
pub use damping::BodyDamping;
pub use edit::{BodyLoad, LoadCount, LoadIndex};
pub use export::{BodyExport, Export, JointExport, RopeExport};
pub use external::{ExternalRowId, RowSide};
pub use layers::ContactLayers;
pub use lock::LockError;
pub use machine::MachineRefusal;
pub use mounted::MountForce;
pub use notes::{Burden, Held, Notebook, Notes};
pub use payload::Payload;
pub use pool::{Quicker, set_thread_start, wide};
pub use pushes::RowPush;
pub use reshape::Piece;
pub use ropes::RopeDesc;
pub use state::{BodyId, CouplingId, JointError, JointId, RopeId, World};
pub use swap::{Placed, StandIn, SwapError, Swapped};
pub use swing::BallLimits;
pub use topology::TeleportError;
pub use touches::Touch;
