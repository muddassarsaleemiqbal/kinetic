//! Wear made real in the networks and the world (plan 1.26, 1.28; `damage-wear-wear-faults.md` §2.2, §2.5 and §2.9): no
//! health bar, only the elements a worn part changes.
//!
//! - [`judder`]: a warped brake disc pushing its caliper's piston back each turn, so that its brake pulses.
//! - [`leak`]: a hose's weep or burst as an orifice from its line to the atmosphere.
//! - [`stud`]: a ball joint worn until its stud pulls out of its socket.
//! - [`terminal`]: a cable end or an earth strap eaten by the weather or left loose, as a resistance in its circuit.
//! - [`vapour`]: wet brake fluid boiling in a hot caliper as a vapour pocket in the caliper's volume.
//! - [`centre_joint`]: the joint that carries oil through a slewing ring, its passages leaking into one another as its seals wear.
//! - [`contact`]: a relay's contacts eroding with every switching and welding on an inrush.
//! - [`fatigue`]: a welded body's weld toes tired by the loads the world puts on it, its frame ringing under them.
//! - [`flex`]: a welded frame and a boom drawn as they bend and twist under what they carry.
//! - [`nuts`]: a wheel's nuts working loose until it comes off.
//! - [`flange`]: a bolted pipe flange weeping where its gasket is no longer pressed, and parting.
//! - [`oil_care`]: a hydraulic tank's dirt, its strainer, its filter with a bypass, and the pumps the dirt grinds open.
//! - [`pin`]: a pin worn loose in its bush by the load it carries and the way it turns, so that it knocks.
//! - [`rod`]: a cylinder's rod buckling at the reach it is pushed at, and folding from there.
//! - [`roller`]: a hinge's rolling bearing spending its life, dragging as it spalls and seizing at the end.
//! - [`rust`]: a joint's member and a steel pipe losing wall to the air, until they break or burst.
//! - [`seal`]: a cylinder's worn seals as the gaps its oil passes them by, so that a load it holds sinks.
//! - [`fit`]: a sliding fit that rust has closed: a caliper's piston, a valve's spindle.
//! - [`seized`]: a bolt rusted fast in its threads: the torque that undoes it, or twists it off.
//! - [`fuse`]: a fuse in its holder as a workshop service insert ([`kn_fault`]).

pub mod centre_joint;
pub mod contact;
pub mod fatigue;
pub mod fit;
pub mod flange;
pub mod flex;
pub mod fuse;
pub mod judder;
pub mod leak;
pub mod nuts;
pub mod oil_care;
pub mod pin;
pub mod rod;
pub mod roller;
pub mod rust;
pub mod seal;
pub mod seized;
pub mod stud;
pub mod terminal;
pub mod vapour;

pub use centre_joint::{CentreJoint, CentreJointSpec};
pub use contact::RelayWear;
pub use fatigue::{Hold, Port, WeldFatigue, WeldedFrame, cracked};
pub use fit::RustedFit;
pub use flange::FlangeLeak;
pub use fuse::FuseSlot;
pub use judder::DiscBrake;
pub use leak::Leak;
pub use nuts::WheelNuts;
pub use oil_care::OilCare;
pub use pin::WornPin;
pub use rod::RodColumn;
pub use roller::WornBearing;
pub use rust::{RustedMember, RustedPipe, thinned};
pub use seal::WornSeals;
pub use seized::{RustedBolt, Undoing};
pub use stud::WornStud;
pub use terminal::Terminal;
pub use vapour::VapourLock;

#[cfg(test)]
mod tests;
