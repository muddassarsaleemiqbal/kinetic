//! What the pitch links must hold: the moments that twist the blades about their own length, and the loads they put on
//! the swashplate and through it on the controls (`air-water-aero.md` §4.1).
//!
//! A blade turns in its feathering bearings with its pitch `θ`, held by its pitch link alone. Taking it as a thin plate
//! of inertia `I_θ` about that axis, the link gives it `I_θ (θ̈ + Ω² sin θ cos θ) − M`:
//!
//! - **The centrifugal flattening** `I_θ Ω² sin θ cos θ`: the pull on the leading and trailing edges has a part that turns
//!   the plate flat into the disc (Johnson, *Helicopter Theory*, 1980, ch. 9's propeller moment). It asks for a push
//!   toward more pitch whenever the collective is up. Under cyclic pitch, `θ̈ = −Ω² θ_cyc` cancels it: the blade swings in
//!   pitch at its own natural rate, one cycle a turn, and a light cyclic stays light.
//! - **The air's moment** `M` about the quarter chord, where the bearings lie: the section's own, which stays small until
//!   it stalls and its centre of pressure runs back (`kn_aero_surface::Section`), and thin-airfoil theory's damping of a
//!   blade turned at `q` in a stream `V`, `c_m = −π q c / 8 V`.
//!
//! Virtual work puts them on the controls without asking how the links are laid out: a small change of collective turns
//! every blade alike, of `θ_1c` each by `cos ψ`, so the controls hold `Σ L`, `Σ L cos ψ` and `Σ L sin ψ` ([`Links`]).

use kn_units::{KilogramMetersSquared, NewtonMeters};

use super::{Rotor, State};

#[cfg(test)]
mod tests;

/// The moments the controls hold the blades' pitch with, over the last step's mean: positive where they must push
/// toward more of that pitch, N·m per radian of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Links {
    /// Against the collective.
    pub collective: NewtonMeters,
    /// Against `θ_1c`.
    pub cosine: NewtonMeters,
    /// Against `θ_1s`.
    pub sine: NewtonMeters,
}

impl Rotor {
    /// One blade's inertia about its feathering axis: the rod whose flapping inertia is the blade's, spread evenly over
    /// the chord as a thin plate, `m c² / 12`. An estimate, since a blade's makers place its nose weight.
    #[must_use]
    pub fn feathering(&self) -> KilogramMetersSquared {
        let chord = self.blade.chord.value();
        KilogramMetersSquared::new(self.blade_mass().value() * chord * chord / 12.0)
    }
}

impl State {
    /// What the pitch links held over the last step.
    #[must_use]
    pub const fn links(&self) -> Links {
        let [collective, cosine, sine] = self.links;
        Links {
            collective: NewtonMeters::new(collective),
            cosine: NewtonMeters::new(cosine),
            sine: NewtonMeters::new(sine),
        }
    }
}
