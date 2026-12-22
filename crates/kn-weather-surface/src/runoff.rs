//! Where the water goes (`weather-precip.md` §1.2). A catchment's rain and melt reach its river through two linear
//! reservoirs side by side, a quick one for the surface flow and a slow one for the base flow (a Nash cascade of one
//! reservoir each; Chow, Maidment & Mays 1988, §7.3), each stepped exactly for a constant input: S' = Iτ +
//! (S − Iτ) e^(−Δt/τ). What smooths shallow ruts, rain on bare ground and its thaws, is added up in
//! [`smooths`] (`terrain.md` §10.2 Q5).

use kn_math::det;
use kn_units::SquareMeters;
use kn_units::{CubicMetersPerSecond, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Seconds};

/// A linear reservoir: outflow S / τ.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reservoir {
    /// The water it holds, per area of catchment.
    pub storage: KilogramsPerSquareMeter,
    /// Its time constant.
    pub constant: Seconds,
}

impl Reservoir {
    /// An empty reservoir of time constant `constant`.
    #[must_use]
    pub fn new(constant: Seconds) -> Self {
        Self { storage: KilogramsPerSquareMeter::new(0.0), constant }
    }

    /// Its outflow now.
    #[must_use]
    pub fn outflow(&self) -> KilogramsPerSquareMeterSecond {
        KilogramsPerSquareMeterSecond::new(self.storage.value() / self.constant.value().max(1.0))
    }

    /// `input` flowing in for `dt`, exactly.
    pub fn step(&mut self, input: KilogramsPerSquareMeterSecond, dt: Seconds) {
        let tau = self.constant.value().max(1.0);
        let steady = input.value() * tau;
        let decay = det::exp(-dt.value().max(0.0) / tau);
        self.storage = KilogramsPerSquareMeter::new(steady + (self.storage.value() - steady) * decay);
    }
}

/// A catchment draining to its river.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Basin {
    /// The surface flow.
    pub quick: Reservoir,
    /// The base flow.
    pub base: Reservoir,
    /// The share of the water that runs off quickly, 0 to 1.
    pub quick_share: f64,
    /// The catchment's area.
    pub area: SquareMeters,
}

impl Basin {
    /// A dry catchment of `area` with the design's middle time constants, 2.5 h quick and 48 h slow, and 60 % of the
    /// water running off quickly (a loam catchment's runoff coefficient; Chow, Maidment & Mays 1988, table 15.1.1).
    #[must_use]
    pub fn new(area: SquareMeters) -> Self {
        Self {
            quick: Reservoir::new(Seconds::new(2.5 * 3600.0)),
            base: Reservoir::new(Seconds::new(48.0 * 3600.0)),
            quick_share: 0.6,
            area,
        }
    }

    /// Rain and melt of `excess` over the catchment for `dt`.
    pub fn step(&mut self, excess: KilogramsPerSquareMeterSecond, dt: Seconds) {
        let share = self.quick_share.clamp(0.0, 1.0);
        self.quick.step(KilogramsPerSquareMeterSecond::new(excess.value() * share), dt);
        self.base.step(KilogramsPerSquareMeterSecond::new(excess.value() * (1.0 - share)), dt);
    }

    /// Fills the slow reservoir until `flow` runs from it, as it does in settled weather, the quick one empty.
    pub fn settle(&mut self, flow: CubicMetersPerSecond) {
        let per_area = flow.value().max(0.0) * 1000.0 / self.area.value().max(1.0);
        self.quick.storage = KilogramsPerSquareMeter::new(0.0);
        self.base.storage = KilogramsPerSquareMeter::new(per_area * self.base.constant.value().max(1.0));
    }

    /// The water on its way to the river, over the whole catchment, m³.
    #[must_use]
    pub fn held(&self) -> f64 {
        (self.quick.storage.value() + self.base.storage.value()) * self.area.value() / 1000.0
    }

    /// The river's discharge from the catchment.
    #[must_use]
    pub fn discharge(&self) -> CubicMetersPerSecond {
        let per_area = self.quick.outflow().value() + self.base.outflow().value();
        CubicMetersPerSecond::new(per_area * self.area.value() / 1000.0)
    }
}

/// The rain a thaw smooths the ground as much as, kg/m². No source gives a figure: the water-erosion model that gives rain's
/// own has none for frost, and wheel paths under a vehicle's own ruts showed no change that could be told over winters of
/// some thirty soil thaws (L. W. Gatto in *Sustaining the Global Farm*, ISCO 1999, P224), so it is set low.
const THAW: f64 = 3.0;
/// The rain that starts to beat the soil down, kg/(m²·s): 2 mm/h.
const BEATS: f64 = 2.0 / 3600.0;

/// How much `dt` of `rate` on bare ground smooths it, as the rain that would: rain over 2 mm/h by its own depth, and a
/// surface that was frozen `before` and is not `after` by [`THAW`].
#[must_use]
pub fn smooths(rate: KilogramsPerSquareMeterSecond, (before, after): (bool, bool), dt: Seconds) -> f64 {
    let rained = if rate.value() > BEATS { rate.value() * dt.value().max(0.0) } else { 0.0 };
    rained + if before && !after { THAW } else { 0.0 }
}

#[cfg(test)]
mod tests;
