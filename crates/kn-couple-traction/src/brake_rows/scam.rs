//! A drum brake worked by an S-cam, as a road truck's and a quarry hauler's are: a chamber's pushrod turns the slack
//! adjuster, whose cam spreads two shoes against the drum (Limpert, *Brake Design and Safety*, 3rd ed., ch. 5 and 6).
//!
//! The cam's lobes have the same radius `r_c`, so the pushrod's push `Q` on an adjuster of length `l` gives the shoes
//! `F₁ + F₂ = η Q l / r_c` between them, and both the same lift, so both linings the same squeeze `N`. About its anchor
//! each shoe has, `h` from the cam, `a` from the drum's middle and `c` from the friction's line,
//!
//! `F h = N (a ∓ μ c)`, less for the shoe the drum drags into its cam's push and more for the other,
//!
//! so `N = (F₁ + F₂) h / 2 a`, the friction's own share of the push cancelling between the two: an S-cam brake neither
//! grabs nor fades the way a brake of one leading shoe does. Its torque is `T = 2 μ N r_d`.

use kn_units::{Meters, NewtonMeters, Newtons};

/// An S-cam brake's measures.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SCam {
    /// The slack adjuster's length.
    pub adjuster: Meters,
    /// The cam's effective radius.
    pub cam: Meters,
    /// The share of the pushrod's work that reaches the shoes: the camshaft's bushes and the rollers take the rest.
    pub efficiency: f64,
    /// A shoe's cam end and the drum's middle, each from the shoe's anchor.
    pub shoe: (Meters, Meters),
    /// The linings' friction.
    pub friction: f64,
    /// The drum's radius.
    pub drum: Meters,
}

impl SCam {
    /// A drum of `diameter` with its shoes in proportion, an adjuster of `adjuster`, a 12.7 mm cam at 0.75 and linings of
    /// 0.4 (typical figures, not one maker's: 16.5 inches and 6 are a road truck's drive axle, 26 an off-highway one's).
    #[must_use]
    pub fn of_drum(diameter: Meters, adjuster: Meters) -> Self {
        let r = 0.5 * diameter.value();
        Self {
            adjuster,
            cam: Meters::new(0.0127),
            efficiency: 0.75,
            shoe: (Meters::new(1.5 * r), Meters::new(0.78 * r)),
            friction: 0.4,
            drum: Meters::new(r),
        }
    }

    /// The torque it brakes its wheel with at pushrod force `push`.
    #[must_use]
    pub fn torque(&self, push: Newtons) -> NewtonMeters {
        let (reach, middle) = (self.shoe.0.value(), self.shoe.1.value());
        let shoes = self.efficiency * push.value().max(0.0) * self.adjuster.value() / self.cam.value();
        let squeeze = 0.5 * shoes * reach / middle;
        NewtonMeters::new(2.0 * self.friction * squeeze * self.drum.value())
    }
}
