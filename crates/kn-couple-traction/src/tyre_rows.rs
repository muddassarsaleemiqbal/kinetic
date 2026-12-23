//! A pneumatic tyre on a wheel body (`tyres-tracks-rail.md` §4.1, §4.2; `tyres.md` §2–§3): the rows `kn-tyre`'s
//! physics gives each step, on a world's wheel.
//!
//! Per wheel and step:
//! - **Normal**: a compliant one-sided row along the road's normal, the gas spring `K_z(p)` of Rhyne (2005) with the
//!   rim's bottoming past its travel, linearised at the deflection the step starts from (its force there exact).
//! - **Along** and **across**: series rows, the carcass spring `k_c = C / σ` in series with the tread's damper of
//!   compliance `V_r σ(F₀) / F₀` (the brush's secant at the last solved force, `V_r` the gated rolling transport),
//!   paired on the friction ellipse `μ_s / μ_0 · μ_i F_z` (Savkoor's sliding fall at the last step's slip speed).
//!   On soil the tread's compliance is instead the secant of Janosi's thrust–slip curve at the last step's slip, and
//!   the cap the contact's Mohr–Coulomb strength with its lugs' walls (`soil`).
//! - **Rolling resistance**: a bounded row on the wheel's spin, its cap `f_rr F_z r_l` (SAE J2452; Wong, *Theory of
//!   Ground Vehicles*, 4th ed., 2008, §1.2), so it opposes rolling and holds nothing past it.
//! - **Brake**: a bounded row on the hub joint, its cap the brake's torque; the heat it makes slipping goes to its
//!   disc's node in a heat network ([`BrakeHeat`]).
//! - **Turn**: a series row about the road's normal, the torsional carcass in series with the tread's spin damper,
//!   its cap the bore torque, so a wheel steered at a standstill meets its twist and then the bore torque (`turn`).
//!
//! A wheel struck hard enough bends its rim and cuts its tyre (`rim`).
//!
//! A tyre given a life of its own ([`Life`]) stands at its own air's pressure and heats, wears and leaks (`life`).
//!
//! The rows act through the wheel's centre with the moment about it of the point the patch's rolling radius below it,
//! toward the contact point (K5; `State::radius`). Where on the rim they come in, for reading its stress, is `seat`. After the step, the series rows' forces and carried deflections and
//! the slip speed are read back as the next step's state.

mod finish;
mod ground;
mod heat;
mod life;
mod prepare;
mod rim;
mod road;
mod seat;
mod soil;
#[cfg(test)]
mod tests;
mod turn;
mod wheel;

pub use ground::{Clods, GroundTyre};
pub use heat::{BrakeHeat, RimHeat};
pub use life::{Around, Life};
pub use road::{ASPHALT_MODULUS, ASPHALT_POISSON, Plane, Road, RoadPoint, Soil};
pub use wheel::Tyre;
