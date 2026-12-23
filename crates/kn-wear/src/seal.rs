//! Lip and piston seals: a ring squeezed into its gland, worn by Archard's law as it slides under the pressure it seals,
//! dh = k · c · (p + p₀) · ds, faster in dirty oil or on a scored rod. While any of its squeeze is left it seals; worn
//! past it, a gap opens round its whole circumference, and the oil finds it (`damage-wear-wear-faults.md` §2.5).
//!
//! What a shaft's lip seal lets by under the few millimetres of oil that stand on it is a film's creep, `Q = π d h³ g H / (12 ν L)` (Poiseuille's between
//! two plates, wound round the shaft; [`Seal::seeps`]): by the cube of its gap, and by its oil's thickness, so a gear case that only sweats in the cold runs out on the road.

use kn_units::{CubicMetersPerSecond, Meters, Pascals, SquareMeters, SquareMetersPerSecond};

/// Gravity, m/s².
const G: f64 = 9.806_65;

/// A cylinder's piston or rod seal.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Seal {
    /// The diameter it slides on: the bore for a piston's, the rod for a gland's.
    pub diameter: Meters,
    /// The depth it is squeezed into its gland by, new: what may wear before it leaks.
    pub squeeze: Meters,
    /// What it presses with where no pressure loads it.
    pub preload: Pascals,
    /// Its wear coefficient on a clean polished rod or bore, in m²/N.
    pub wear: f64,
    /// How much faster than that it wears now: 1 clean, tens on a pitted rod or in gritty oil.
    pub grit: f64,
    /// The depth worn so far, in metres.
    worn: f64,
}

impl Seal {
    /// A new seal on a clean surface.
    #[must_use]
    pub const fn new(diameter: Meters, squeeze: Meters, preload: Pascals, wear: f64) -> Self {
        Self { diameter, squeeze, preload, wear, grit: 1.0, worn: 0.0 }
    }

    /// Slides it `slide` holding `pressure`, and gives the depth worn.
    pub fn slide(&mut self, pressure: Pascals, slide: Meters) -> Meters {
        let pressed = pressure.value().max(0.0) + self.preload.value();
        let depth = self.wear * self.grit.max(0.0) * pressed * slide.value().abs();
        self.worn += depth;
        Meters::new(depth)
    }

    /// Fits a new one in its place.
    pub fn renew(&mut self) {
        self.worn = 0.0;
    }

    /// The depth worn so far.
    #[must_use]
    pub const fn worn(&self) -> Meters {
        Meters::new(self.worn)
    }

    /// The gap round it: none while any of its squeeze is left.
    #[must_use]
    pub fn gap(&self) -> Meters {
        Meters::new((self.worn - self.squeeze.value()).max(0.0))
    }

    /// Tears `depth` off its lip at once: a nick from the shaft's spline as it was fitted, or a stone.
    pub fn tear(&mut self, depth: Meters) {
        self.worn += depth.value().max(0.0);
    }

    /// What creeps by it under `head` of an oil of `viscosity`, its lip `along` the shaft.
    #[must_use]
    pub fn seeps(&self, head: Meters, viscosity: SquareMetersPerSecond, along: Meters) -> CubicMetersPerSecond {
        let (h, resists) = (self.gap().value(), 12.0 * viscosity.value() * along.value());
        if resists <= 0.0 {
            return CubicMetersPerSecond::new(0.0);
        }
        let round = core::f64::consts::PI * self.diameter.value();
        CubicMetersPerSecond::new(round * h * h * h * G * head.value().max(0.0) / resists)
    }

    /// The area the oil passes it by: its gap all round.
    #[must_use]
    pub fn leak(&self) -> SquareMeters {
        SquareMeters::new(core::f64::consts::PI * self.diameter.value() * self.gap().value())
    }
}
