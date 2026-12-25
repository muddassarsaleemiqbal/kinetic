//! How the world is stepped: its gravity, its step and its substeps.

use kn_math::DVec3;
use kn_units::{MetersPerSecondSquared, Seconds};

/// How the world is stepped.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// Gravitational acceleration, world (y is up), in m/s².
    pub gravity: DVec3,
    /// One step's length.
    pub step: Seconds,
    /// Substeps per step.
    pub substeps: usize,
    /// Whether a tree's light branches have joint blocks of their own, solved one after another, rather than every
    /// joint row of the tree in one exact block (`block/branch.rs`). On by default; off, the solve is the exact one
    /// the split is measured against.
    pub branch_blocks: bool,
    /// Steps between finding contacts (at least one): contacts are found with a speculative margin covering this many
    /// steps' motion, and found again sooner if any body leaves the bounds that margin gave it (`kn-physics`,
    /// `world/step.rs`). Packing the lone bodies' constraints and the sleep update follow the same cadence.
    pub detect_steps: usize,
    /// The most sweeps either solver's pass gives one contact's rows (and the general solver a part's rows), the packed
    /// solver's relaxing pass counting a constraint unsettled past it (`World::unsettled`; `lone/solve.rs`, `solve.rs`).
    /// At least one.
    pub contact_sweeps: usize,
    /// The most sweeps the packed solver's biased pass gives one contact's rows, where `contact_sweeps` caps its
    /// relaxing pass (`lone/stages.rs`). At least one. Four of every five sweeps a step are the biased pass's, so a
    /// pile's worst frame hangs on this one number. Four since decision §1566, where thirty-two was measured to buy
    /// nothing: the held ladder of `tests::pour` moves 7.4 nm at four against 8.4 at thirty-two, of the 10 µm it is
    /// allowed, and the stress collapse costs a third more at thirty-two. Decision §1455 has the cap's own history.
    pub bias_sweeps: usize,
    /// How fast a contact pressed out of rest swings back, Hz: its stiffness. A load `F` on a body of mass `m` sags it by `F / (m ω²)`,
    /// 0.28 mm for a body under its own weight at 30 Hz. The solver takes at most a quarter of its substeps' rate, so stiffer contacts than
    /// 60 Hz need a finer step. An eighth is a better limit, as 30 Hz is at 240: at a quarter a slender tower that nothing lets sleep rocks itself over
    /// (decision §1580). A structure that stands by its shape alone, as a stone arch does, needs both (decision §1514).
    #[serde(default = "contact_hertz")]
    pub contact_hertz: f64,
}

/// Box2D v3's (Catto, "Solver2D", 2024).
const fn contact_hertz() -> f64 {
    30.0
}

impl Default for Settings {
    /// Standard gravity (9.806 65 m/s², ISO 80000-3), 240 steps a second of one substep each, light branches in blocks
    /// of their own. The gate's budgets are on this basis (plan 17.3, decisions §27): the substep is as long as 60 Hz's
    /// four, and contacts are found at every one of them.
    fn default() -> Self {
        Self {
            gravity: DVec3::new(0.0, -9.806_65, 0.0),
            step: Seconds::new(1.0 / 240.0),
            substeps: 1,
            branch_blocks: true,
            detect_steps: 1,
            contact_sweeps: 32,
            bias_sweeps: 4,
            contact_hertz: contact_hertz(),
        }
    }
}

impl Settings {
    /// These settings with each one that is out of its range replaced by the default's: a step that is not a
    /// positive, finite length takes 1/60 s, zero substeps one, a gravity that is not finite standard gravity. Every
    /// substep divides by its length, and a step of zero made every impulse infinite (the safety audit, R3).
    #[must_use]
    pub fn checked(self) -> Self {
        let default = Self::default();
        Self {
            gravity: if self.gravity.is_finite() { self.gravity } else { default.gravity },
            step: if self.step.value() > 0.0 && self.step.value().is_finite() { self.step } else { default.step },
            substeps: self.substeps.max(1),
            branch_blocks: self.branch_blocks,
            detect_steps: self.detect_steps.max(1),
            contact_sweeps: self.contact_sweeps.max(1),
            bias_sweeps: self.bias_sweeps.max(1),
            contact_hertz: if self.contact_hertz > 0.0 && self.contact_hertz.is_finite() {
                self.contact_hertz
            } else {
                default.contact_hertz
            },
        }
    }

    /// The magnitude of gravity.
    #[must_use]
    pub fn g(&self) -> MetersPerSecondSquared {
        MetersPerSecondSquared::new(self.gravity.length())
    }

    /// A substep's length when the step is split into `substeps`.
    #[must_use]
    pub fn substep_length(&self, substeps: usize) -> Seconds {
        Seconds::new(self.step.value() / f64::from(u32::try_from(substeps.max(1)).unwrap_or(1)))
    }
}
