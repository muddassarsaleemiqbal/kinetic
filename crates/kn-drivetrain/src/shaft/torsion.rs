//! A compliant shaft with backlash (`shaft`, `flexible_coupling`, dual-mass `flywheel`; `machines-drivetrain.md`
//! §5.1): a torsional spring `K_t = G J_p / L`, `J_p = π (d_o⁴ − d_i⁴) / 32`, and damper `c_t` between two hinges'
//! rates (Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §3-12), in series with a
//! deadband of `±δ / 2` (spline or tooth clearance).
//!
//! The twist is measured from the hinges' own angles once, `x = Σ rₖ θₖ − x₀` at the first step, and the solver's
//! rows carry it on from there with their sides' motion, across steps (its spring rows' positions and its stops' gaps);
//! a row is set again only when its damping changes, at the position the solver carried it to. (Until issue #114 the
//! solver's carried position drifted from its sides' angles where a side was also in a ratio coupling, and the twist
//! was set from the angles each step instead: `docs/decisions.md` §203, §242.) The spring and the deadband are two
//! one-sided implicit spring rows, one a flank: each pushes only once its flank is reached, so inside the deadband
//! neither pushes, a flank met within a step is met inside the solve, and which row carries the load is the
//! side bit (§5.1). Each flank's damper acts only while that flank touched at the step's start, so the shaft is not
//! damped across its free play. With no deadband it is one row; with no stiffness given, the flanks are rigid stops.

use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Radians};

use crate::line::{Driveline, Motion, Part, Plan, RowId, RowKind, Shaft, Solved};

/// A compliant shaft's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TorsionSpec {
    /// The torsional stiffness, `None` for a rigid shaft (its deadband only).
    pub stiffness: Option<NewtonMetersPerRadian>,
    /// The torsional damping.
    pub damping: NewtonMeterSecondsPerRadian,
    /// The deadband's full width `δ` (zero for none).
    pub lash: Radians,
}

impl TorsionSpec {
    /// A tube's torsional stiffness, `G π (d_o⁴ − d_i⁴) / (32 L)`, N·m/rad, for shear modulus `g` (Pa), outer and
    /// inner diameters and length (m).
    #[must_use]
    pub fn tube(g: f64, outer: f64, inner: f64, length: f64) -> NewtonMetersPerRadian {
        let jp = core::f64::consts::PI * (outer.powi(4) - inner.powi(4)) / 32.0;
        NewtonMetersPerRadian::new(if length > 0.0 { g * jp / length } else { 0.0 })
    }

    /// A damping of ratio `zeta` on stiffness `k` against inertia `j`, `2 ζ √(k J)`.
    #[must_use]
    pub fn damping_for(zeta: f64, k: NewtonMetersPerRadian, j: f64) -> NewtonMeterSecondsPerRadian {
        NewtonMeterSecondsPerRadian::new(2.0 * zeta * libm::sqrt((k.value() * j).max(0.0)))
    }
}

/// A compliant shaft between two shafts' hinges (its twist `rₐ θₐ + r_b θ_b`; ratios `1, −1` for a plain shaft).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Torsion {
    spec: TorsionSpec,
    terms: [(Shaft, f64); 2],
    rows: [RowId; 2],
    rest: Option<f64>,
    twist: f64,
    torque: f64,
    side: i8,
}

impl Torsion {
    /// A compliant shaft from `a` to `b`, untwisted and in the middle of its deadband at the first step.
    pub fn new(line: &mut Driveline, a: (Shaft, f64), b: (Shaft, f64), spec: TorsionSpec) -> Self {
        let back = |(s, r): (Shaft, f64)| (s, -r);
        let rows = [line.row(back(a), Some(back(b)), RowKind::OPEN), line.row(a, Some(b), RowKind::OPEN)];
        Self { spec, terms: [a, b], rows, rest: None, twist: 0.0, torque: 0.0, side: 0 }
    }

    /// The twist past the middle of the deadband at the last step's end.
    #[must_use]
    pub const fn twist(&self) -> Radians {
        Radians::new(self.twist)
    }

    /// The torque it carried over the last step, on its first shaft.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Which flank carried the load over the last step: 1 the upper (twist past `+δ/2`), −1 the lower, 0 neither.
    #[must_use]
    pub const fn side(&self) -> i8 {
        self.side
    }

    /// The twist `Σ rₖ θₖ` from the shafts' angles.
    fn raw(&self, motion: &Motion<'_>) -> f64 {
        self.terms.iter().map(|&(s, r)| r * motion.angle(s)).sum()
    }
}

impl Part for Torsion {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        // The twist at the step's start: from the angles at the first step, then as the solver carried it.
        let x = match self.rest {
            Some(_) => self.twist,
            None => {
                self.rest = Some(self.raw(motion));
                0.0
            }
        };
        let half = 0.5 * self.spec.lash.value().max(0.0);
        let c = self.spec.damping.value().max(0.0);
        let [upper, lower] = self.rows;
        let (up, down) = (half - x, x + half);
        let Some(k) = self.spec.stiffness.map(|k| k.value().max(0.0)) else {
            // Rigid flanks: two stops, each closing its gap at most to zero; with no deadband, one rigid row.
            if half > 0.0 {
                carry(plan, upper, RowKind::Unilateral { gap: up });
                carry(plan, lower, RowKind::Unilateral { gap: down });
            } else {
                plan.set(upper, RowKind::OPEN);
                plan.set(lower, RowKind::friction(crate::line::RIGID));
            }
            return;
        };
        let spring = |position: f64, damping: f64, least: f64| {
            if k + damping > 0.0 {
                RowKind::Compliant { stiffness: k, damping, position, least, most: f64::INFINITY }
            } else {
                RowKind::OPEN
            }
        };
        if half > 0.0 {
            carry(plan, upper, spring(up, if up <= 0.0 { c } else { 0.0 }, 0.0));
            carry(plan, lower, spring(down, if down <= 0.0 { c } else { 0.0 }, 0.0));
        } else {
            plan.set(upper, RowKind::OPEN);
            carry(plan, lower, spring(x, c, f64::NEG_INFINITY));
        }
    }

    fn settle(&mut self, motion: &Motion<'_>, solved: &Solved<'_>) {
        let [upper, lower] = self.rows;
        let (u, l) = (solved.force(upper), solved.force(lower));
        self.torque = l - u;
        self.side = if u > 0.0 {
            1
        } else if l > 0.0 {
            -1
        } else {
            0
        };
        // The lower row's position is the twist past the lower flank, `x + δ/2` (`x` itself with no deadband); a rigid
        // shaft with no deadband holds no position, and its twist is the angles'.
        let half = 0.5 * self.spec.lash.value().max(0.0);
        self.twist = solved.position(lower).map_or_else(|| self.raw(motion) - self.rest.unwrap_or(0.0), |p| p - half);
    }
}

/// Sets `row` to `want`, but where it already is the same spring or stop, at the position the solver has carried it
/// to: set afresh, a row's position is measured from `want`'s, and the solver's carried twist would be thrown away.
fn carry(plan: &mut Plan<'_>, row: RowId, want: RowKind) {
    let kind = match (plan.kind(row), want) {
        (Some(now @ RowKind::Unilateral { .. }), RowKind::Unilateral { .. }) => now,
        (
            Some(now @ RowKind::Compliant { stiffness, damping, least, most, .. }),
            RowKind::Compliant { stiffness: k, damping: c, least: l, most: m, .. },
        ) if (stiffness, damping, least, most) == (k, c, l, m) => now,
        _ => want,
    };
    plan.set(row, kind);
}
