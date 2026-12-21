//! Tread wear (`tyres.md` §4.2; Schallamach & Turner, *Wear* 3(1), 1960; Grosch & Schallamach, *Wear* 4(5), 1961):
//! the volume worn is proportional to the frictional work, spread over the tread's band,
//!
//! ```text
//! Δh = k_w f_abr f_Twear E_slip / (b_eff 2π r₀)
//! ```
//!
//! `k_w = 2.1 × 10⁻¹¹ m³/J` for a summer or all-season road tyre, `f_abr` the surface's abrasiveness (1.0 asphalt)
//! and `f_Twear` the grip window's blistering (`GripWindow::wear`).

use kn_units::{Joules, Meters};

/// The road tyre's abradability `k_w`, m³/J.
pub const ABRADABILITY: f64 = 2.1e-11;

/// The legal minimum tread depth, 1.6 mm.
pub const LEGAL_DEPTH: Meters = Meters::new(1.6e-3);

/// A tyre's tread.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tread {
    /// Its depth when new, `h₀`.
    pub new: Meters,
    /// Its depth now.
    pub depth: Meters,
    /// The compound's abradability relative to the road tyre's (0.8 truck, 1.3 winter, 3.5 slick, 0.6 OTR).
    pub abradability: f64,
}

impl Tread {
    /// A new tread `depth` deep.
    #[must_use]
    pub const fn new(depth: Meters, abradability: f64) -> Self {
        Self { new: depth, depth, abradability }
    }

    /// The depth lost to sliding work `work` on a surface of abrasiveness `abrasive`, with blistering `blister`, over
    /// a band `tread` wide on a tyre of free radius `free`.
    #[must_use]
    pub fn loss(&self, work: Joules, abrasive: f64, blister: f64, (tread, free): (Meters, Meters)) -> Meters {
        let band = tread.value() * 2.0 * core::f64::consts::PI * free.value();
        if band.is_nan() || band <= 0.0 {
            return Meters::new(0.0);
        }
        let k = ABRADABILITY * self.abradability * abrasive.max(0.0) * blister.max(0.0);
        Meters::new(k * work.value().abs() / band)
    }

    /// The tread after that loss; never below bald.
    #[must_use]
    pub fn worn(self, loss: Meters) -> Self {
        Self { depth: Meters::new((self.depth.value() - loss.value().max(0.0)).max(0.0)), ..self }
    }

    /// How far it is worn toward the legal limit: 0 new, 1 at 1.6 mm, past 1 toward bald.
    #[must_use]
    pub fn worn_share(&self) -> f64 {
        let span = self.new.value() - LEGAL_DEPTH.value();
        if span.is_nan() || span <= 0.0 {
            return 0.0;
        }
        ((self.new.value() - self.depth.value()) / span).max(0.0)
    }
}
