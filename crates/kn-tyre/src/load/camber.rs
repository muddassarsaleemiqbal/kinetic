//! Camber thrust, camber spin, ply-steer and conicity as equivalent slip, and the carcass's scrub moment
//! (`tyres.md` §2.3, §2.5):
//!
//! ```text
//! tan α_γ = k_γ sin γ                     k_γ = C_γ / C_α: 0.08–0.14 radial, 0.25–0.38 bias-ply (Gillespie 1992, ch. 10)
//! M_z,γ   = c_Mγ F_z a sin γ              c_Mγ ≈ 0.03–0.06
//! M_scrub = −F_x F_y / k_cy               the carcass's lateral deflection moving the longitudinal force's line
//! ```
//!
//! Ply-steer reverses with the rolling direction; conicity does not. Both add to the lateral slip, so a well aligned car
//! is pulled only slightly (the road's crown is met by the camber of the road plane).

use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use crate::brush::Slip;

/// A tyre's camber coefficients.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camber {
    /// The camber stiffness over the cornering stiffness `k_γ`.
    pub thrust: f64,
    /// The camber spin moment's coefficient `c_Mγ`.
    pub spin: f64,
}

impl Camber {
    /// Radial: `k_γ = 0.11`, `c_Mγ = 0.045`, the middles of the cited ranges.
    pub const RADIAL: Self = Self { thrust: 0.11, spin: 0.045 };
    /// Bias-ply, aircraft and kart: `k_γ = 0.315`, `c_Mγ = 0.045`.
    pub const BIAS: Self = Self { thrust: 0.315, spin: 0.045 };

    /// The coefficients of a tyre built as `construction`.
    #[must_use]
    pub const fn of(construction: crate::patch::Construction) -> Self {
        match construction {
            crate::patch::Construction::Radial => Self::RADIAL,
            crate::patch::Construction::Bias => Self::BIAS,
        }
    }

    /// The lateral slip camber `camber` stands for: `tan α_γ = k_γ sin γ`, positive camber (the top leaning left) giving
    /// a force to the left.
    #[must_use]
    pub fn slip(&self, camber: Radians) -> f64 {
        self.thrust * libm::sin(camber.value())
    }

    /// The camber spin moment `c_Mγ F_z a sin γ` under `load` on a patch of half-length `half_length`.
    #[must_use]
    pub fn moment(&self, load: Newtons, half_length: Meters, camber: Radians) -> NewtonMeters {
        NewtonMeters::new(self.spin * load.value().max(0.0) * half_length.value() * libm::sin(camber.value()))
    }
}

/// A tyre's built-in steer: ply-steer and conicity.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Alignment {
    /// Ply-steer `α_ply` (about ±0.15°), reversing with the rolling direction.
    pub ply_steer: Radians,
    /// Conicity `α_con` (about ±0.08°), the same either way.
    pub conicity: Radians,
}

impl Alignment {
    /// The lateral slip they stand for, rolling forward or not.
    #[must_use]
    pub fn slip(&self, forward: bool) -> f64 {
        let ply = if forward { self.ply_steer.value() } else { -self.ply_steer.value() };
        libm::tan(ply + self.conicity.value())
    }

    /// The slip offset of camber `camber` under `camber_law` with this alignment: what the series rows' bias carries
    /// (`crate::relax::SeriesRows::offset`).
    #[must_use]
    pub fn with_camber(&self, camber_law: &Camber, camber: Radians, forward: bool) -> Slip {
        Slip { x: 0.0, y: camber_law.slip(camber) + self.slip(forward) }
    }
}

/// The carcass's scrub moment `−F_x F_y / k_cy`: the tread base deflects `F_y / k_cy` sideways (`+y` left), and the
/// longitudinal force acting there turns about the patch normal. In the brush's frame (`M_z = −t F_y` at small slip)
/// braking in a turn adds to the pneumatic trail's moment with the opposite sign, so a hard enough brake reverses the
/// aligning moment (Pacejka 2012 §3.4).
#[must_use]
pub fn scrub_moment(force: [Newtons; 2], lateral_carcass: f64) -> NewtonMeters {
    if lateral_carcass.is_nan() || lateral_carcass <= 0.0 {
        return NewtonMeters::new(0.0);
    }
    NewtonMeters::new(-force[0].value() * force[1].value() / lateral_carcass)
}
