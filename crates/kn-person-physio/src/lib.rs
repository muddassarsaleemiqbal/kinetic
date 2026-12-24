//! The person's light physiology (`docs/design/person-physiology-camera.md` §1; plan 1.35): only where effort or the
//! weather shapes the work. There is no hunger and no thirst (`PLAN.md` §12.3).
//!
//! - [`metabolic`]: the metabolic rate of walking with a load by Pandolf, Givoni & Goldman (1977), of running by the
//!   ACSM equation, with Pandolf's terrain factors, and of arm work through muscle's efficiency.
//! - [`fatigue`]: the anaerobic reserve W′ above critical power (Skiba et al. 2012), and what an emptying reserve
//!   does to speed and strength.
//! - [`thermal`]: cold and heat by Gagge's two-node model of core and skin (ASHRAE Fundamentals ch. 9), in air or
//!   in water, with wet clothing.
//! - [`vibration`]: ISO 2631-1's frequency weightings `W_k` and `W_d` as biquads at 240 Hz, and the seat's running
//!   weighted acceleration.
//! - [`shock`]: what mains current from a hand to the feet does: felt, held, no breath, the heart.
//! - [`breath`]: the air they breathe: too little oxygen, too much carbon dioxide, carbon monoxide in the blood, smoke.
//! - [`airway`]: the breath held under water, and drowning.
//! - [`Physio`]: one person's state, stepped from what they do and where they are.
//!
//! The crate is on the foundation and the body alone (`person` group, rank 11): plain numbers in, plain numbers out.
//! `kn-couple-person` reads the body's speed and work, the weather and the cab into it.

pub mod airway;
pub mod breath;
pub mod crush;
pub mod fatigue;
pub mod metabolic;
mod physio;
pub mod shock;
pub mod thermal;
pub mod vibration;

pub use airway::Airway;
pub use breath::{Breath, Breathed, Breathing};
pub use physio::{Activity, Physio, Readout};
pub use shock::Shock;
