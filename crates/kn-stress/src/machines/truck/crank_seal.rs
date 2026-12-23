//! The lip seal at the back of the engine's crankshaft, and the clutch beside it (`damage-wear-wear-faults.md` §2.3): what gets by the lip runs down the flywheel, and is flung out over
//! the faces wherever the clutch stands open. Pressed together they take none. A film of ten microns wets a facing through (an **estimate**), and a wet one grips half as hard and less.

use kn_units::{CubicMeters, Meters, Pascals, RadiansPerSecond, Seconds, SquareMetersPerSecond};
use kn_wear::{Clutch as Facing, Seal};

/// The seal: its shaft and its squeeze, m, what it presses with, Pa, and its wear rate, m²/N, as the gearbox's; its lip along the shaft, the oil that splashes against it, m, and
/// what a careless fitting tears off it, m.
const SEAL: (f64, f64, f64, f64) = (0.100, 0.5e-3, 60e3, 1.5e-17);
const LIP: (f64, f64, f64) = (4e-3, 5e-3, 0.8e-3);
/// The engine's oil warm: a 15W-40's at 95 °C.
const OIL: SquareMetersPerSecond = SquareMetersPerSecond::new(16e-6);
/// The share of what gets by that the open faces catch, and the film that wets one through, m.
const CATCHES: f64 = 0.2;
const FILM: f64 = 10e-6;

/// The seal.
pub(super) struct CrankSeal {
    seal: Seal,
    lost: f64,
}

impl CrankSeal {
    pub(super) const fn new() -> Self {
        let (shaft, squeeze, preload, wear) = SEAL;
        let seal = Seal::new(Meters::new(shaft), Meters::new(squeeze), Pascals::new(preload), wear);
        Self { seal, lost: 0.0 }
    }

    /// Whether it is torn.
    pub(super) fn torn(&self) -> bool {
        self.seal.gap().value() > 0.0
    }

    /// Tears it, or fits a new one; and says whether it is torn now.
    pub(super) fn tear(&mut self) -> bool {
        if self.torn() {
            *self = Self::new();
        } else {
            self.seal.tear(Meters::new(LIP.2));
        }
        self.torn()
    }

    /// What has got by it since it was fitted.
    pub(super) const fn lost(&self) -> CubicMeters {
        CubicMeters::new(self.lost)
    }

    /// A step of `dt` with the crank at `speed`: it wears, leaks, and wets `facing` while the clutch stands `open`.
    pub(super) fn step(&mut self, facing: &mut Facing, speed: RadiansPerSecond, open: bool, dt: Seconds) {
        let along = Meters::new(0.5 * SEAL.0 * speed.value().abs() * dt.value());
        let _ = self.seal.slide(Pascals::ZERO, along);
        // Standing, the sump's oil lies under the shaft.
        if !self.torn() || speed.value().abs() < 1.0 {
            return;
        }
        let (lip, head, _) = LIP;
        let by = self.seal.seeps(Meters::new(head), OIL, Meters::new(lip)).value() * dt.value();
        self.lost += by;
        if open {
            facing.oil = (facing.oil + CATCHES * by / (facing.faces * facing.area() * FILM)).min(1.0);
        }
    }
}
