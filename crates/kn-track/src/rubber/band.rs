//! The capstan limit and the stretched band.
//!
//! A belt wrapped an angle `θ` round a drum with friction `μ` slips once its tight side's tension passes
//! `T_slack e^{μθ}` (Euler 1762, Eytelwein 1808; Meriam & Kraige, *Engineering Mechanics: Statics*, 7th ed., 2012,
//! §6/8), so the most force the drum passes to the band is `T_slack (e^{μθ} − 1)`. Wet mud on the drum lowers `μ`
//! and with it the drive.
//!
//! The band's cords are a spring along it: stretched from a rest length `L₀` to the path `L` round the wheels at
//! centres `C`, it carries `T = EA (L − L₀) / L₀` (Hooke; Gere & Goodno, *Mechanics of Materials*, 8th ed., 2013,
//! §2.2), `EA` the cords' axial stiffness (`tracks.md` §6.2 gives 4–12 MN). The path is the exact open belt
//! ([`crate::running::open_belt_length`]).

use kn_units::{Meters, Newtons, Radians};

use crate::running::open_belt_length;

/// The most tension a drum wrapped `wrap` with friction `friction` holds on its tight side against `slack`:
/// `T_slack e^{μθ}`.
#[must_use]
pub fn capstan_limit(slack: Newtons, wrap: Radians, friction: f64) -> Newtons {
    let exponent = friction.max(0.0) * wrap.value().max(0.0);
    slack.max(Newtons::new(0.0)) * libm::exp(exponent)
}

/// The most force the drum passes to the band: `T_slack (e^{μθ} − 1)`.
#[must_use]
pub fn friction_drive(slack: Newtons, wrap: Radians, friction: f64) -> Newtons {
    capstan_limit(slack, wrap, friction) - slack.max(Newtons::new(0.0))
}

/// A band's steel cords.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cords {
    /// Their axial stiffness `EA` together.
    pub stiffness: Newtons,
    /// The tension that breaks them.
    pub strength: Newtons,
}

/// A rubber band: its rest length and its cords' axial stiffness.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    /// The band's length unstretched.
    pub rest: Meters,
    /// The cords' axial stiffness `EA`.
    pub stiffness: Newtons,
}

impl Band {
    /// The tension stretching the band round a path `path` long: `EA (L − L₀) / L₀`, zero when slack.
    #[must_use]
    pub fn tension(&self, path: Meters) -> Newtons {
        let rest = self.rest.value();
        if rest.is_nan() || rest <= 0.0 {
            return Newtons::new(0.0);
        }
        Newtons::new((self.stiffness.value() * (path.value() - rest) / rest).max(0.0))
    }

    /// The tension round wheels of radii `sprocket` and `idler` at centres `centres`; `None` where the belt does not
    /// close.
    #[must_use]
    pub fn tension_at(&self, sprocket: Meters, idler: Meters, centres: Meters) -> Option<Newtons> {
        open_belt_length(sprocket, idler, centres).map(|path| self.tension(path))
    }
}
