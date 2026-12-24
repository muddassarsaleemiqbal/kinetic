//! A load on the chest, and what it leaves of the breath (`person.md` §9.3's "a sustained crush force on the torso",
//! which `PLAN.md` §25 Q1 option B names a clinic trigger; `kn_person_body::ImpactEvent::crush`).
//!
//! A person pinned under a load cannot fill their chest against it, and what kills them is want of air, not the load
//! itself. The figures are Byard and Wick's biomechanical model of fatal compression asphyxia and the historical cases
//! it gathers (*Journal of Forensic and Legal Medicine*, 2017; Manchester Metropolitan's copy of it):
//!
//! - **Borne.** Volunteers under 1,000 N of distributed static chest load broke no ribs and lost nothing of their
//!   breathing that mattered.
//! - **Diaphragm only.** At about 2,000 N they are down to breathing with the diaphragm, which is the 204 kg of
//!   Spiggot's case; 180 kg was survived with speech.
//! - **Flail chest.** 2,550 ± 250 N of static load gives an adult male a flail chest, the thing that makes a
//!   compression asphyxia fatal; 260 kg killed where 180 kg had not, and 284 and 320 kg were fatal.
//! - A dynamic blow needs more, about 4,050 ± 320 N over some 50 ms, which is the impact side of the same paper and
//!   is counted by [`kn_person_body::Severity`], not here.
//!
//! Between the first two, the breath left is taken to fall in a straight line, and between the second and the flail
//! load it falls to nothing: the paper gives no curve, and none of the cases would settle one. What comes out is a
//! share of a whole breath, which the airway takes as the share of their want of air that they can meet
//! ([`crate::airway::Airway::step`]).

use kn_math::det;
use kn_units::Newtons;

/// The chest load a person bears with nothing to show for it, N.
pub const BORNE: f64 = 1_000.0;
/// The load that leaves them breathing with the diaphragm alone, N, and the share of a breath that leaves.
pub const DIAPHRAGM: f64 = 2_000.0;
const LEFT: f64 = 0.35;
/// The load that gives an adult male a flail chest, N.
pub const FLAIL: f64 = 2_550.0;
/// How wide the paper's own spread of that load is, N.
pub const SPREAD: f64 = 250.0;

/// The share of a whole breath a chest under `load` can still draw: 1 up to [`BORNE`], falling to [`LEFT`] at
/// [`DIAPHRAGM`] and to nothing at [`FLAIL`].
#[must_use]
pub fn breathes(load: Newtons) -> f64 {
    let n = det::max(load.value(), 0.0);
    if n <= BORNE {
        1.0
    } else if n <= DIAPHRAGM {
        1.0 - (1.0 - LEFT) * (n - BORNE) / (DIAPHRAGM - BORNE)
    } else if n < FLAIL {
        LEFT * (FLAIL - n) / (FLAIL - DIAPHRAGM)
    } else {
        0.0
    }
}

/// Whether `load` on the chest gives a flail chest, which is the clinic: at or above [`FLAIL`].
#[must_use]
pub fn flail(load: Newtons) -> bool {
    load.value() >= FLAIL
}

#[cfg(test)]
mod tests;
