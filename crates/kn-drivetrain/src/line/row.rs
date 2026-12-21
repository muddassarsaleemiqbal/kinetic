//! A driveline's rows and ratio couplings: what it asks the multibody solver to solve between its shafts' hinges
//! (`machines-drivetrain.md` §1.1; the solver's external rows, `docs/decisions.md` §123).

/// A shaft of a driveline: one hinge's rate in the solver that steps it (a leaf hinge on its housing,
/// `machines-drivetrain.md` §1.1). Its index in the driveline's shafts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct Shaft(pub(crate) usize);

impl Shaft {
    /// The shaft's index in its driveline (the order its shafts were made in).
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }
}

/// A row of a driveline, its index in the driveline's rows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct RowId(pub(crate) usize);

impl RowId {
    /// The row's index in its driveline.
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }
}

/// A ratio coupling of a driveline, its index in the driveline's couplings.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct CouplingId(pub(crate) usize);

impl CouplingId {
    /// The coupling's index in its driveline.
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }
}

/// What a row holds, the solver's external row kinds (`docs/decisions.md` §123) on the row's rate
/// `J ω = Σ ratioₖ ωₖ` and its generalized force `λ` (N·m on hinges), which puts `ratioₖ λ` on shaft `k`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum RowKind {
    /// Dry friction: `J ω = rate` while `|λ| ≤ max(0, cap + slope |J ω|)`, the cap read at the solve's iterate (a
    /// clutch, a brake, a synchroniser cone, a dog held to its teeth's strength).
    Bounded {
        /// The cap at no slip, N·m.
        cap: f64,
        /// The cap's change with the slip's size, N·m·s/rad.
        slope: f64,
        /// The rate held, rad/s.
        rate: f64,
    },
    /// One way: `λ ≥ 0` and `J ω ≥ rate` (a sprag freewheel).
    OneWay {
        /// The least rate, rad/s.
        rate: f64,
    },
    /// A stop: `λ ≥ 0`, its gap closing at most to zero (one flank of a lash).
    Unilateral {
        /// The gap, rad.
        gap: f64,
    },
    /// An implicit spring and damper: `λ = −k C − c J ω` within `[least, most]`, its position `C` carried on by the
    /// solver with the row's motion (a compliant shaft; with no stiffness, a viscous coupling).
    Compliant {
        /// The stiffness, N·m/rad.
        stiffness: f64,
        /// The damping, N·m·s/rad.
        damping: f64,
        /// The position as set, rad.
        position: f64,
        /// The least force, N·m.
        least: f64,
        /// The most force, N·m.
        most: f64,
    },
}

impl RowKind {
    /// A row that carries nothing: a bounded row of no cap (an open clutch).
    pub const OPEN: Self = Self::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };

    /// A viscous coupling of `damping`, N·m·s/rad, unbounded: a compliant row of no stiffness.
    #[must_use]
    pub const fn damper(damping: f64) -> Self {
        Self::Compliant { stiffness: 0.0, damping, position: 0.0, least: f64::NEG_INFINITY, most: f64::INFINITY }
    }

    /// Friction of `cap`, N·m, holding the row still.
    #[must_use]
    pub const fn friction(cap: f64) -> Self {
        Self::Bounded { cap, slope: 0.0, rate: 0.0 }
    }

    /// Whether setting this kind in place of `other` keeps the row's position: the same spring at the same position,
    /// or a kind that holds no position at all. A change otherwise measures the position afresh in the solver.
    #[must_use]
    pub fn keeps_position(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Unilateral { gap: a }, Self::Unilateral { gap: b }) => a == b,
            (Self::Compliant { position: a, .. }, Self::Compliant { position: b, .. }) => a == b,
            (Self::Unilateral { .. } | Self::Compliant { .. }, _)
            | (_, Self::Unilateral { .. } | Self::Compliant { .. }) => false,
            _ => true,
        }
    }
}

/// A row: its terms (one shaft, or two whose ratio-weighted rates add) and its kind.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Row {
    /// The first term: a shaft and its ratio.
    pub first: (Shaft, f64),
    /// The second term, if any.
    pub second: Option<(Shaft, f64)>,
    /// What it holds now.
    pub kind: RowKind,
    /// Whether its kind changed since the solver last took it.
    pub changed: bool,
    /// Whether its ratios changed since the solver last took them.
    pub moved: bool,
    /// Its force over the last step, N·m along its direction.
    pub force: f64,
    /// Its rate at the end of the last step, rad/s.
    pub rate: f64,
    /// Its position as the solver carries it (a stop's gap, a spring's twist), where it holds one.
    pub position: Option<f64>,
}

/// A ratio coupling: `Σ ratioₖ ωₖ = 0` held exactly, for good (an always-meshed gear pair, a planetary set's Willis
/// equation, an open differential).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coupling {
    /// Its terms, two or three: a shaft and its ratio.
    pub terms: Vec<(Shaft, f64)>,
    /// Its force over the last step: the torque on term `k` is `ratioₖ` times it, N·m.
    pub force: f64,
}
