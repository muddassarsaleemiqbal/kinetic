//! A plastic hinge (`damage-wear-structure.md` §3.4; plan 1.25): a member's section past its plastic moment turns
//! on, keeping what it turned when unloaded. Bilinear with kinematic hardening (Neal, *The Plastic Methods of
//! Structural Analysis*, 3rd ed. 1977, ch. 1; Simo and Hughes, *Computational Inelasticity*, 1998, §1.4): elastic at
//! stiffness `k_e` while `|M − α| ≤ M_p`; past it the plastic turn grows so that the tangent is `k_t = r k_e`
//! (`r = E_t / E`), with the back moment `α = H θ_p`, `H = k_e k_t / (k_e − k_t)`. Unloading is elastic, so a hinge
//! loaded past `M_p` and let go keeps its plastic turn: the member's permanent bend.

use kn_units::{NewtonMeters, NewtonMetersPerRadian, Radians};

/// A plastic hinge's state.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hinge {
    /// The elastic rotational stiffness `k_e`.
    pub stiffness: NewtonMetersPerRadian,
    /// The plastic moment `M_p = W_pl f_y`.
    pub plastic_moment: NewtonMeters,
    /// The hardening ratio `r = E_t / E`, below 1.
    pub hardening: f64,
    /// The plastic turn it keeps, `θ_p`.
    pub plastic: Radians,
    /// The back moment `α`.
    back: f64,
}

impl Hinge {
    /// A hinge of elastic stiffness `stiffness`, plastic moment `plastic_moment` and hardening `hardening`, unturned.
    #[must_use]
    pub const fn new(stiffness: NewtonMetersPerRadian, plastic_moment: NewtonMeters, hardening: f64) -> Self {
        Self { stiffness, plastic_moment, hardening, plastic: Radians::new(0.0), back: 0.0 }
    }

    /// The hardening modulus `H`.
    fn modulus(&self) -> f64 {
        let (ke, r) = (self.stiffness.value(), self.hardening.clamp(0.0, 0.999_999));
        ke * r / (1.0 - r)
    }

    /// Loads it to `moment`, returning its whole turn `θ = θ_p + M / k_e`; the plastic part grows if the moment
    /// passes the yield surface.
    pub fn load(&mut self, moment: NewtonMeters) -> Radians {
        let m = moment.value();
        let excess = (m - self.back).abs() - self.plastic_moment.value();
        let h = self.modulus();
        if excess > 0.0 && h > 0.0 {
            let grow = (m - self.back).signum() * excess / h;
            self.plastic = Radians::new(self.plastic.value() + grow);
            self.back += h * grow;
        }
        Radians::new(self.plastic.value() + m / self.stiffness.value())
    }

    /// The moment it carries at a whole turn `turn`, growing the plastic part as needed.
    pub fn turn(&mut self, turn: Radians) -> NewtonMeters {
        let ke = self.stiffness.value();
        let trial = ke * (turn.value() - self.plastic.value());
        let excess = (trial - self.back).abs() - self.plastic_moment.value();
        if excess <= 0.0 {
            return NewtonMeters::new(trial);
        }
        let h = self.modulus();
        let grow = (trial - self.back).signum() * excess / (ke + h);
        self.plastic = Radians::new(self.plastic.value() + grow);
        self.back += h * grow;
        NewtonMeters::new(ke * (turn.value() - self.plastic.value()))
    }

    /// Whether it is past its plastic moment at `moment`.
    #[must_use]
    pub fn yields_at(&self, moment: NewtonMeters) -> bool {
        (moment.value() - self.back).abs() > self.plastic_moment.value()
    }
}

#[cfg(test)]
mod tests;
