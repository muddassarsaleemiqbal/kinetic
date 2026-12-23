//! A fishplated joint between two rails' ends (`rail.md` §4.4, decisions §1101): two plates bolted against their webs, that hold them in line and let them grow.
//!
//! The bolts press the plates on and the rails slide in their grip, some 50 kN of it. A gap is left for the summer: 6 mm where the rails are as warm as they
//! are to lie without stress, which a 13.7 m rail grows shut in some 40 K. Shut, the ends push as a welded rail does. The other way the holes in the rails' webs let
//! the bolts give 13 mm, and then they bear, until they shear.

use kn_units::{Meters, Newtons};
use serde::{Deserialize, Serialize};

/// The joint.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Fish {
    /// The gap its rails were laid with.
    pub laid: Meters,
    /// The widest its bolts let it stand.
    pub most: Meters,
    /// What it takes to slide a rail in it.
    pub grips: Newtons,
    /// What its bolts bear before they shear.
    pub bolts: Newtons,
}

impl Fish {
    /// Two plates and four bolts, as Australian and British track has them: a gap of 6 mm that shuts at 0 and is fully open at 13 (Australian Rail Track
    /// Corporation, *ETM-06-11*); some 50 kN of grip, as a modern four-bolted joint is said to have (C. Ciobanu, "Maximum joint expansion gap", *Railway track blog*, 2016). The two bolts through each
    /// rail are 24 mm of grade 8.8 (chosen), 353 mm² each in the thread, in double shear at 0.6 of their 800 MPa.
    pub const FOUR: Self = Self {
        laid: Meters::new(0.006),
        most: Meters::new(0.013),
        grips: Newtons::new(50e3),
        bolts: Newtons::new(2.0 * 2.0 * 353e-6 * 0.6 * 800e6),
    };
}

/// It as it stands.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(super) struct Fished {
    pub(super) fish: Fish,
    /// How much wider the gap is than it was laid, m.
    wider: f64,
}

impl Fished {
    pub(super) const fn new(fish: Fish) -> Self {
        Self { fish, wider: 0.0 }
    }

    /// Its gap, m.
    pub(super) fn gap(&self) -> f64 {
        (self.fish.laid.value() + self.wider).max(0.0)
    }

    /// What it pulls with, its rails and it `longer` by so much than they were laid and the rails `stiff`, N/m; how much more for each metre;
    /// and how it then stands. The rails take what the grip holds, and the gap the rest.
    pub(super) fn pulls(mut self, longer: f64, stiff: f64) -> (f64, f64, Self) {
        let grips = self.fish.grips.value();
        let trial = stiff * (longer - self.wider);
        if trial.abs() <= grips {
            return (trial, stiff, self);
        }
        let [shut, open] = [-self.fish.laid.value(), (self.fish.most - self.fish.laid).value()];
        let slid = longer - grips.copysign(trial) / stiff;
        self.wider = slid.clamp(shut.min(open), open);
        let bears = self.wider.to_bits() != slid.to_bits();
        (stiff * (longer - self.wider), if bears { stiff } else { 0.0 }, self)
    }
}
