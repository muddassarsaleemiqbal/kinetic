//! The person in the world (`docs/design/person-body-balance.md` §1.1, §2.3, §2.4, §3, §4; plan 1.33).
//!
//! - [`rig`]: the fifteen segments of `kn-person-body` as one `kn-physics` tree rooted at the pelvis, spawned at
//!   rest, standing on level or sloping ground, each joint driven by implicit spring-and-damper rows clamped to a
//!   person's strength (§1.4), its segments in one collision group.
//! - [`belt`]: the seat belt's two webbing rows on a seated occupant, one-sided and load-limited.
//! - [`brace`]: leaning into a push the hands give, the boots' friction taking it.
//! - [`climb`]: climbing a ladder, the reduced climber's holds as rows on its rungs, three points always holding.
//! - [`crouch`]: crouching, the knees bent and the trunk ahead over the feet.
//! - `drives`: how firmly a leg's drives hold for what the leg does.
//! - [`getup`]: getting up from lying face down onto hands and feet, through the drives alone (§4.4).
//! - [`ground`]: the boot's sinkage in soft soil and snow, by `kn-terrain-soil`'s Bekker–Reece law.
//! - [`hands`]: an arm reaching a grip by `kn-person-interact`'s reach, and a grasp holding the hand to a control
//!   through capped rows.
//! - [`haul`]: hands that work a handle, a jack's or a spanner's, the body leant over it.
//! - [`hold`]: a posture held through those rows: each joint's target, or the shanks' world rotation for the ankles;
//!   a standing ankle's balance torque passed from the shank to the ground.
//! - [`land`]: landing a drop: crouched in the air, the knees giving under a set ground force, standing back up.
//! - [`lean`]: leaning into a support that holds the body up, the ankles slack.
//! - [`leap`]: jumping, from standing with both legs and from a run with one.
//! - [`fall`]: falling braced and lying still, the fall machine fed from the bodies (§4.1, §4.2).
//! - [`live`]: a hand on something live, drawn away from it or held shut by its current.
//! - [`lunge`]: the body carried over one foot and up onto it: a high step's mount, the rise from the ground.
//! - [`occupant`]: whoever sits in a cab, one block while the ride is calm and the whole body in a hard stop.
//! - [`run`]: running, one foot at a time and none between.
//! - [`seat`]: sitting down onto a seat, and sitting with relaxed legs, the trunk on the backrest.
//! - `support`: the support under the feet as it moves, its velocity and its gated acceleration (§2.2).
//! - [`statics`]: each joint's static torque against gravity and the feet's support, fed forward to the drives.
//! - [`stand`]: standing still, the ankles' torques from the capture point (§2.1) holding the centre of mass over the
//!   quiet-stance point, and the hip strategy's pike past the soles' reach.
//! - [`step`]: the capture step when the hips cannot hold it either: the reaction, the free leg's swing to where the
//!   capture point will be, the weight's shift onto it, and the rear foot closing up.
//! - `stood`: what each foot stands on, or stood on till just now.
//! - [`stop`]: each ankle's stop at the end of its dorsiflexion.
//! - [`stoop`]: both hands at one's work, and the trunk bent over it.
//! - [`tool`]: a tool picked up, brought where it is wanted and put down.
//! - [`uneven`]: standing on uneven ground, each leg reaching its own ground and the pelvis lowered (foot IK).
//! - [`walk`]: walking at a commanded speed over the ground's footfalls (`kn-person-motion`'s plan), each step a
//!   capture-point step aimed at its planned footfall.
//! - [`water`]: each segment's buoyancy and the current's drag in a level body of water, and a life jacket (§3).
//! - [`wind`]: the wind's drag on each segment, and the lean into it (§7.2).
//!
//! The balance laws are `kn-person-balance`'s; this crate senses the bodies, asks the laws, and sets the rows.

pub mod afar;
pub mod airbag;
mod along;
pub mod belt;
pub mod blow;
mod brace;
pub mod climb;
pub mod column;
pub mod crouch;
mod drives;
mod drown;
pub mod fall;
pub mod getup;
pub mod ground;
pub mod hands;
pub mod haul;
pub mod hold;
pub mod land;
pub mod lean;
pub mod leap;
mod leg;
pub mod live;
pub mod lod;
pub mod lunge;
pub mod mantle;
pub mod occupant;
pub mod rail;
pub mod reduced;
pub mod rig;
mod roll;
pub mod run;
pub mod scramble;
pub mod seat;
pub mod slide;
mod slope;
pub mod snag;
pub mod soles;
pub mod stand;
pub mod statics;
pub mod step;
mod stood;
pub mod stoop;
pub mod stop;
mod support;
mod swim;
pub mod tool;
pub mod uneven;
pub mod walk;
pub mod water;
pub mod wield;
pub mod wind;

pub use hold::{Orders, Posture};
pub use rig::{BOOT, CLOTHED, Gain, Person, SpawnError};
pub use step::Landing;

#[cfg(test)]
mod tests;
