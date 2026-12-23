//! The planar wedge ahead of a tool and its least-force failure plane.
//!
//! Reece's fundamental earthmoving equation (Reece, "The fundamental equation of earth-moving mechanics", *Proc.
//! IMechE* 179(3F), 1964) with McKyes's planar-wedge factors (McKyes, *Soil Cutting and Tillage*, Elsevier, 1985,
//! ch. 4), McKyes and Ali's side crescents (*J. Terramechanics* 14(2):43–58, 1977) and Swick and Perumpral's speed
//! term (*J. Terramechanics* 25(1):43–56, 1988), as `terrain.md` §4.1 writes them:
//!
//! ```text
//! P(β) = (γ d² N_γ + c d N_c + q d N_q + c_a d N_ca + ρ v² d N_a) · w + Q N_Q
//! D    = cos(α + δ) + sin(α + δ) cot(β + φ)
//! r    = d (cot α + cot β),   cos ρ_c = cot α / (cot α + cot β),   s = (r / w) sin ρ_c
//! N_γ  = (r / 2d)(1 + 2s/3) / D,   N_c = (1 + cot β cot(β + φ))(1 + s) / D,   N_q = (r / d)(1 + s) / D
//! N_ca = (1 − cot α cot(β + φ)) / D,   N_a = (tan β + cot(β + φ)) / (D (1 + tan β cot α))
//! H = P sin(α + δ) + c_a d w cot α,   V = P cos(α + δ) − c_a d w
//! ```
//!
//! **Ground that slopes ahead** (`docs/decisions.md` §1202). The surface over the lip is `d` high and climbs at `i` away from it, `t = tan i`. The tool's face and the failure plane then come out of it at
//! heights over the lip of
//!
//! ```text
//! d_f = d / (1 + t cot α),   d_p = d / (1 − t cot β)
//! ```
//!
//! and the wedge between is the triangle of the lip and those two points. Its weight is `½ γ d_f d_p (cot α + cot β)`, the cohesion works along a plane `d_p / sin β` long, the adhesion along a face `d_f / sin α` long, the surcharge on a
//! breadth `r = d_f cot α + d_p cot β`, and the soil runs through the plane at `ρ v d_p`. So each factor is the level one with its own height in it: `N_γ` times `d_f d_p / d²`, `N_c` and `N_a` times `d_p / d`, `N_ca` times
//! `d_f / d`, `r` as above. On a smooth or rough wall its least is Coulomb's passive pressure under a sloping backfill, which the tests hold it to. Only planes steeper than the slope come out of it at all; where it falls away they may lie level or fall too.
//!
//! `Q` is the whole weight of the soil a tool has heaped on the wedge, however long that is, and `N_Q = 1 / D` (D. Holz, A. Azimi and
//! M. Teichmann, "Real-time simulation of mining and earthmoving operations: a level set approach", 2013, as Wagner and others
//! give it, arXiv:2309.02575, eq. 2).

use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians};

/// The steepest rake the planar wedge holds for: 100° (`terrain.md` §4.1, pre-validation 2026-12-12). Past it a
/// tool is dragged on its back, which is bearing and sliding, not cutting.
pub const MAX_RAKE: Radians = Radians::new(100.0 * core::f64::consts::PI / 180.0);

/// The margin kept off each end of the failure plane's range: 0.5° (`terrain.md` §4.1).
const MARGIN: f64 = 0.5 * core::f64::consts::PI / 180.0;

/// Points in the coarse bracket, and golden-section steps after it (`terrain.md` §4.1).
const BRACKET: usize = 16;
const GOLDEN_STEPS: usize = 16;

/// A tool's lip cutting soil, and the soil it cuts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tool {
    /// The rake `α`: the angle of the tool face from the horizontal, measured on the side of the cut.
    pub rake: Radians,
    /// The cutting depth `d`: how high the surface stands over the lip.
    pub depth: Meters,
    /// How steeply the surface climbs ahead of there, less than nothing where it falls away.
    pub slope: Radians,
    /// The tool's width `w`.
    pub width: Meters,
    /// Whether soil fails round the tool's ends as McKyes and Ali's crescents (an open blade or tine); false where
    /// side walls stop it (a bucket) or for a two-dimensional cut.
    pub crescents: bool,
    /// The soil's unit weight `γ`.
    pub unit_weight: PascalsPerMeter,
    /// Its cohesion `c`.
    pub cohesion: Pascals,
    /// Its friction angle `φ`.
    pub friction: Radians,
    /// The soil–tool friction angle `δ`.
    pub tool_friction: Radians,
    /// The soil–tool adhesion `c_a`.
    pub adhesion: Pascals,
    /// The surcharge `q` on the surface ahead.
    pub surcharge: Pascals,
    /// The weight `Q` of what the tool has heaped on the wedge.
    pub heaped: Newtons,
    /// The soil's density, for the speed term.
    pub density: KilogramsPerCubicMeter,
    /// The tool's speed through the soil.
    pub speed: MetersPerSecond,
}

/// The equation's dimensionless factors at one failure plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutFactors {
    /// `N_γ`, the soil weight's.
    pub gamma: f64,
    /// `N_c`, the cohesion's.
    pub cohesion: f64,
    /// `N_q`, the surcharge's.
    pub surcharge: f64,
    /// `N_Q`, the heaped weight's.
    pub heaped: f64,
    /// `N_ca`, the adhesion's.
    pub adhesion: f64,
    /// `N_a`, the speed term's.
    pub speed: f64,
}

/// A cut's result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cut {
    /// The failure plane's angle `β*` from the horizontal.
    pub plane: Radians,
    /// The soil's force on the tool face `P`, at least zero.
    pub force: Newtons,
    /// The draft `H`, against the direction of cutting.
    pub draft: Newtons,
    /// The vertical force `V`: positive down into the soil, negative lifting the tool.
    pub vertical: Newtons,
}

/// The factors for `tool` on the failure plane at `plane` from the horizontal; `None` where the wedge does not close
/// (its denominator is not positive).
#[must_use]
pub fn cut_factors(tool: &Tool, plane: Radians) -> Option<CutFactors> {
    let (a, b, phi, delta) = (tool.rake.value(), plane.value(), tool.friction.value(), tool.tool_friction.value());
    let d = tool.depth.value();
    let cot = |x: f64| libm::cos(x) / libm::sin(x);
    let (cot_a, cot_bp) = (cot(a), cot(b + phi));
    let den = libm::cos(a + delta) + libm::sin(a + delta) * cot_bp;
    if (den.is_nan() || den <= 0.0) || (d.is_nan() || d <= 0.0) {
        return None;
    }
    let climbs = libm::tan(tool.slope.value());
    let (sin_b, cos_b) = libm::sincos(b);
    let (face, open) = (1.0 + climbs * cot_a, sin_b - climbs * cos_b);
    if (face.is_nan() || face <= 0.0) || (open.is_nan() || open <= 0.0) {
        return None;
    }
    // How high the tool's face and the failure plane come out of the ground and how far off that is, over `d`: a plane may lie level or fall where the ground falls faster.
    let (face, open, off) = (1.0 / face, sin_b / open, cos_b / open);
    let back = face * cot_a;
    let reach = back + off;
    let r = d * reach;
    let s = if tool.crescents && tool.width.value() > 0.0 {
        // sin ρ_c from cos ρ_c = cot α / (cot α + cot β), each with its height.
        let cos_rho = (back / reach).clamp(-1.0, 1.0);
        r / tool.width.value() * libm::sqrt(1.0 - cos_rho * cos_rho)
    } else {
        0.0
    };
    let tan_b = libm::tan(b);
    Some(CutFactors {
        gamma: 0.5 * (back * open + off * face) * (1.0 + 2.0 * s / 3.0) / den,
        cohesion: (open + off * cot_bp) * (1.0 + s) / den,
        surcharge: r / d * (1.0 + s) / den,
        heaped: 1.0 / den,
        adhesion: face * (1.0 - cot_a * cot_bp) / den,
        speed: open * (tan_b + cot_bp) / (den * (1.0 + tan_b * cot_a)),
    })
}

/// `P(β)` for `tool`, or `None` where the wedge does not close.
fn force_at(tool: &Tool, plane: f64) -> Option<f64> {
    let n = cut_factors(tool, Radians::new(plane))?;
    let d = tool.depth.value();
    let v = tool.speed.value();
    let per_width = tool.unit_weight.value() * d * d * n.gamma
        + tool.cohesion.value() * d * n.cohesion
        + tool.surcharge.value() * d * n.surcharge
        + tool.adhesion.value() * d * n.adhesion
        + tool.density.value() * v * v * d * n.speed;
    Some(per_width * tool.width.value() + tool.heaped.value() * n.heaped)
}

/// The failure plane's range for `tool`: `(0.5° + max(i, −φ), min(89.5°, 180° − α − δ − φ − 0.5°))`, `None` where it is empty.
fn plane_range(tool: &Tool) -> Option<(f64, f64)> {
    let right = core::f64::consts::FRAC_PI_2;
    let upper = (right - MARGIN)
        .min(core::f64::consts::PI - tool.rake.value() - tool.tool_friction.value() - tool.friction.value() - MARGIN);
    // It comes out of the ground, and is no steeper down than what lies on it would slide by itself.
    let lower = MARGIN
        + if tool.slope.value() < 0.0 { tool.slope.value().max(-tool.friction.value()) } else { tool.slope.value() };
    (upper > lower).then_some((lower, upper))
}

/// The least-force cut for `tool` (`terrain.md` §4.1): `P` minimised over the failure plane by a 16-point bracket
/// and 16 golden-section steps (a fixed 32 evaluations, no state carried between calls, so the same on any thread),
/// clamped at zero so adhesion never pulls soil onto the tool; `None` past [`MAX_RAKE`], for a depth or width that is
/// not positive, or where no plane closes the wedge.
#[must_use]
pub fn cut(tool: &Tool) -> Option<Cut> {
    if tool.rake.value() > MAX_RAKE.value()
        || (tool.rake.value().is_nan() || tool.rake.value() <= 0.0)
        || (tool.width.value().is_nan() || tool.width.value() <= 0.0)
    {
        return None;
    }
    let (lo, hi) = plane_range(tool)?;
    let (plane, force) = least(|b| force_at(tool, b), lo, hi)?;
    let p = force.max(0.0);
    let (a, delta) = (tool.rake.value(), tool.tool_friction.value());
    let face = 1.0 + libm::tan(tool.slope.value()) * libm::cos(a) / libm::sin(a);
    let edge = tool.adhesion.value() * tool.depth.value() / face * tool.width.value();
    Some(Cut {
        plane: Radians::new(plane),
        force: Newtons::new(p),
        draft: Newtons::new(p * libm::sin(a + delta) + edge * libm::cos(a) / libm::sin(a)),
        vertical: Newtons::new(p * libm::cos(a + delta) - edge),
    })
}

/// The least value of `f` on `[lo, hi]`, with where it is: a uniform bracket, then golden-section steps inside the
/// best point's neighbours. Points where `f` is `None` count as no candidate.
pub(crate) fn least(f: impl Fn(f64) -> Option<f64>, lo: f64, hi: f64) -> Option<(f64, f64)> {
    let step = (hi - lo) / 15.0;
    let at = |i: usize| lo + step * f64::from(u32::try_from(i).unwrap_or(0));
    let mut best: Option<(usize, f64)> = None;
    for i in 0..BRACKET {
        if let Some(v) = f(at(i))
            && best.is_none_or(|(_, b)| v < b)
        {
            best = Some((i, v));
        }
    }
    let (i, mut value) = best?;
    let mut place = at(i);
    let (mut a, mut b) = (at(i.saturating_sub(1)), at((i + 1).min(BRACKET - 1)));
    let ratio = 0.5 * (libm::sqrt(5.0) - 1.0);
    let probe = |x: f64| f(x).unwrap_or(f64::INFINITY);
    let (mut x1, mut x2) = (b - ratio * (b - a), a + ratio * (b - a));
    let (mut f1, mut f2) = (probe(x1), probe(x2));
    for _ in 0..GOLDEN_STEPS {
        if f1 <= f2 {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - ratio * (b - a);
            f1 = probe(x1);
        } else {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + ratio * (b - a);
            f2 = probe(x2);
        }
    }
    for (x, v) in [(x1, f1), (x2, f2)] {
        if v < value {
            value = v;
            place = x;
        }
    }
    Some((place, value))
}
