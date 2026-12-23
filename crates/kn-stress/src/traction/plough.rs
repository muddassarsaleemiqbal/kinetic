//! C4's tractors ploughing (`tyres-tracks-rail.md` §6.1): T4's four tractors and their six-furrow mouldboard ploughs
//! (`terrain.md` §7.1), each now driven on its own four tyres (`kn_couple_traction::GroundTyre`) where T4's rigs were
//! pushed by ideal drives on test wheels. Each tractor is a 4WD of its class: 650/65R38 rear and 540/65R28 front
//! agricultural tyres, three quarters filled with liquid ballast, its front wheels on steered knuckles. Each wheel is
//! held by its drive to the speed its place on the tractor asks (the tractor's speed along its path and the yaw its
//! steering gives it), as a 4WD with its axles geared together does on a straight, with its differentials free in a
//! turn; the plough's draft is carried into the tractor's frame and out through its tyres' shear on the field's loam,
//! so the tyres slip as much as their soil asks (Janosi and Hanamoto; Wong, *Theory of Ground Vehicles*, 4th ed.,
//! 2008, §2.5). Each tractor steers by T4's Stanley rule through its front knuckles, and works T4's laps of its strip.

mod drive;
mod gangs;
mod hitch;
mod legs;
pub mod scene;
mod tractor;

pub use hitch::Holds;
pub use kn_terrain_tool::Guard;
pub use scene::{
    Asks, BUDGET, CLAY, Fitted, GangReading, Implement, LegReading, Reading, STONES, Scene, determinism, measure,
    round_trip, scene,
};
pub(crate) use scene::{Gauge, tractor_on};
pub use tractor::Tractor;

#[cfg(test)]
mod tests;
