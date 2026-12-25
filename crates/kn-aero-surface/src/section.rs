//! An airfoil section's lift, drag and pitching moment at any angle of attack (§2.2).
//!
//! - **Attached flow:** thin-airfoil lift `c_l = a (α − α₀)` with a quadratic drag polar `c_d = c_d0 + k c_l²` and a
//!   constant moment about the quarter chord (Abbott & von Doenhoff, *Theory of Wing Sections*, 1959, ch. 4 and 7).
//! - **Past the stall, to 180°:** the Viterna–Corrigan flat-plate model (Viterna & Corrigan, NASA CP-2230, 1982),
//!   matched to the attached values at the stall, `C_D,max = 1.11 + 0.018 AR` (at most 2.0). Between 90° and
//!   `180° − α_s` the reversed side mirrors it with its lift scaled by 0.7, and near 180° the section works backwards
//!   as a thin airfoil with 0.7 of its slope, the usual extension of the model to the whole circle (NREL's
//!   AirfoilPrep worksheet, Hansen 2012). The joins at the stall are blended over ±3° by a smoothstep, so lift and
//!   drag are continuous with their slopes there.
//! - **Centre of pressure:** at the quarter chord while attached, moving to 0.5 c at 90° and 0.75 c at 180° (§2.2).
//! - **Compressibility:** the lift slope grows by Prandtl–Glauert's `1/√(1 − M²)`, held at `M = 0.82`, and wave drag
//!   `20 (M − M_crit)⁴` rises past the critical Mach number `M_crit = M_dd − (0.1/80)^(1/3)`, which is where it has to start for its slope
//!   to come to the 0.1 that defines divergence at Korn's `M_dd = 0.87 − t/c − c_l/10` (Mason, *Analytic models for technology integration
//!   in aircraft design*, AIAA 90-3262, 1990).
//!
//! - **Reynolds number** ([`Section::at`]): away from the one its numbers are for, the greatest lift goes by 0.3 of itself for a tenfold change and the least drag as its `−1/6` power, which join the NACA 0012's 1.6 and 0.0058 at 6 million (Abbott & von
//!   Doenhoff) with some 1.0 and 0.0093 at a third of a million (Jacobs & Sherman, NACA TR-586, 1937).
//!
//! The section's numbers are given by whoever builds it (a catalogue of published sections is content); a thin
//! airfoil, [`Section::thin`], is the inviscid check.

mod stall;

use core::f64::consts::{FRAC_PI_2, LOG10_E, PI};

use kn_math::det;
use kn_units::Radians;

use stall::{Viterna, smoothstep};

/// Half the width of the blend between attached and separated flow at each stall, rad (3°).
const BLEND: f64 = 0.052_359_877_559_829_88;
/// Lift slope and lift of the section working backwards, as a fraction of its forward values (AirfoilPrep).
pub(crate) const REVERSED: f64 = 0.7;
/// Prandtl–Glauert's correction is held at this Mach number (§2.2).
const MACH_HOLD: f64 = 0.82;
/// Korn's technology factor for a conventional section (Mason 1990).
const KORN: f64 = 0.87;
/// How the greatest lift goes with the Reynolds number, of itself for a tenfold change, the power that the least drag goes by, and the numbers that either is taken between.
const SCALES: (f64, f64) = (0.3, -1.0 / 6.0);
const BETWEEN: (f64, f64) = (1.0e5, 2.0e7);
/// Wave drag's coefficient past the critical Mach number (§2.2), and how far short of drag divergence that is: `(0.1 / (4 · 20))^(1/3)`.
const WAVE: f64 = 20.0;
const EARLY: f64 = 0.107_721_734_501_594_2;

/// An airfoil section's shape, as numbers: its lift slope, stall and drag polar.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Section {
    /// Lift slope `a₀`, per radian (2π for a thin airfoil).
    pub lift_slope: f64,
    /// Angle of zero lift (negative for positive camber).
    pub zero_lift: Radians,
    /// Highest lift coefficient, at the positive stall.
    pub lift_max: f64,
    /// Lowest lift coefficient, at the negative stall (a negative number).
    pub lift_min: f64,
    /// Lowest profile drag coefficient.
    pub drag_min: f64,
    /// Lift-dependent profile drag, `k` in `c_d0 + k c_l²`.
    pub drag_lift: f64,
    /// Pitching moment about the quarter chord while attached (nose up positive).
    pub moment: f64,
    /// Thickness ratio `t/c`.
    pub thickness: f64,
    /// The aspect ratio the post-stall drag sees (Viterna–Corrigan's `C_D,max`); 2D sections use a large one.
    pub aspect: f64,
    /// The Reynolds number that these are for; zero for a section that is taken as the same at any.
    #[serde(default)]
    pub reynolds: f64,
}

/// A section's coefficients at one angle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coefficients {
    /// Lift, perpendicular to the flow.
    pub lift: f64,
    /// Drag, along the flow.
    pub drag: f64,
    /// Pitching moment about the quarter chord, nose up positive.
    pub moment: f64,
}

impl Section {
    /// A symmetric thin airfoil (`a₀ = 2π`) with constant profile drag `drag_min` and a stall at `|c_l| = 1.5`,
    /// 12 % thick: the inviscid check of §7.1's AERO-01.
    #[must_use]
    pub const fn thin(drag_min: f64) -> Self {
        Self {
            lift_slope: 2.0 * PI,
            zero_lift: Radians::new(0.0),
            lift_max: 1.5,
            lift_min: -1.5,
            drag_min,
            drag_lift: 0.0,
            moment: 0.0,
            thickness: 0.12,
            aspect: 1.0e3,
            reynolds: 0.0,
        }
    }

    /// It at Reynolds number `reynolds`, on its chord.
    #[must_use]
    pub fn at(&self, reynolds: f64) -> Self {
        if self.reynolds <= 0.0 || reynolds.is_nan() {
            return *self;
        }
        let over = det::clamp(reynolds, BETWEEN.0, BETWEEN.1) / self.reynolds;
        // One logarithm serves both: a power of its own costs a rotor's blades three times this.
        let ln = det::ln(over);
        let lift = det::max(1.0 + SCALES.0 * ln * LOG10_E, 0.3);
        Self {
            lift_max: self.lift_max * lift,
            lift_min: self.lift_min * lift,
            drag_min: self.drag_min * det::exp(SCALES.1 * ln),
            ..*self
        }
    }

    /// The coefficients at angle of attack `alpha` (any angle; wrapped to ±180°) and Mach number `mach`.
    #[must_use]
    pub fn coefficients(&self, alpha: Radians, mach: f64) -> Coefficients {
        let alpha = wrap(alpha.value());
        let held = det::min(det::max(mach, 0.0), MACH_HOLD);
        let slope = self.lift_slope / det::sqrt(1.0 - held * held);
        let zero = self.zero_lift.value();
        let mut c = if alpha >= zero {
            self.side(alpha - zero, slope, self.lift_max)
        } else {
            let c = self.side(zero - alpha, slope, -self.lift_min);
            Coefficients { lift: -c.lift, drag: c.drag, moment: -c.moment }
        };
        c.moment += self.moment * self.attached_weight(alpha, slope);
        let divergence = KORN - self.thickness - c.lift.abs() / 10.0;
        let over = det::max(mach - (divergence - EARLY), 0.0);
        c.drag += WAVE * over * over * over * over;
        c
    }

    /// The lift alone of [`Section::coefficients`].
    pub(crate) fn lift(&self, alpha: f64, mach: f64) -> f64 {
        let alpha = wrap(alpha);
        let held = det::min(det::max(mach, 0.0), MACH_HOLD);
        let slope = self.lift_slope / det::sqrt(1.0 - held * held);
        let zero = self.zero_lift.value();
        if alpha >= zero {
            self.side(alpha - zero, slope, self.lift_max).lift
        } else {
            -self.side(zero - alpha, slope, -self.lift_min).lift
        }
    }

    /// The angle of attack at the positive stall, measured from zero lift, at Mach `mach`.
    #[must_use]
    pub fn stall(&self, mach: f64) -> Radians {
        let held = det::min(det::max(mach, 0.0), MACH_HOLD);
        Radians::new(self.lift_max * det::sqrt(1.0 - held * held) / self.lift_slope)
    }

    /// One side's coefficients at `x` (0 to π) from zero lift, with lift slope `slope` and stall lift `top`; the moment
    /// is the separated flow's alone (the attached moment is added by the caller, weighted).
    fn side(&self, x: f64, slope: f64, top: f64) -> Coefficients {
        let stall = top / slope;
        // Short of the blend it is the attached flow's alone.
        if x <= stall - BLEND {
            let lift = slope * x;
            return Coefficients { lift, drag: self.drag_min + self.drag_lift * lift * lift, moment: 0.0 };
        }
        let drag_at = |lift: f64| self.drag_min + self.drag_lift * lift * lift;
        let viterna = Viterna::new(stall, top, drag_at(top), self.aspect);
        let attached = Coefficients { lift: slope * x, drag: drag_at(slope * x), moment: 0.0 };
        let separated = if x <= FRAC_PI_2 {
            viterna.at(x)
        } else {
            let mirrored = viterna.at(PI - x);
            let mirrored = Coefficients { lift: -REVERSED * mirrored.lift, ..mirrored };
            let back = -REVERSED * slope * (PI - x);
            let backwards = Coefficients { lift: back, drag: drag_at(back / REVERSED), moment: 0.0 };
            mix(mirrored, backwards, smoothstep((x - (PI - stall - BLEND)) / (2.0 * BLEND)))
        };
        let separated = with_pressure_centre(separated, x);
        mix(attached, separated, smoothstep((x - (stall - BLEND)) / (2.0 * BLEND)))
    }

    /// How much of the flow at angle of attack `alpha` is attached forwards, and how much backwards, the rest having let go, at Mach number `mach`.
    pub(crate) fn follows(&self, alpha: f64, mach: f64) -> (f64, f64) {
        let held = det::min(det::max(mach, 0.0), MACH_HOLD);
        let (alpha, slope) = (wrap(alpha), self.lift_slope / det::sqrt(1.0 - held * held));
        let zero = self.zero_lift.value();
        let (x, top) = if alpha >= zero { (alpha - zero, self.lift_max) } else { (zero - alpha, -self.lift_min) };
        let back = smoothstep((x - (PI - top / slope - BLEND)) / (2.0 * BLEND));
        (self.attached_weight(alpha, slope), if x <= FRAC_PI_2 { 0.0 } else { back })
    }

    /// The most a plate of its aspect ratio is pushed by square to the stream, a coefficient.
    pub(crate) fn square_on(&self) -> f64 {
        stall::most(self.aspect)
    }

    /// How attached the flow is at `alpha` (1 attached, 0 separated), for the attached pitching moment.
    fn attached_weight(&self, alpha: f64, slope: f64) -> f64 {
        let zero = self.zero_lift.value();
        let (x, top) = if alpha >= zero { (alpha - zero, self.lift_max) } else { (zero - alpha, -self.lift_min) };
        1.0 - smoothstep((x - (top / slope - BLEND)) / (2.0 * BLEND))
    }
}

/// Separated flow's moment about the quarter chord: the centre of pressure at `0.25 + 0.5 x/π` chords (§2.2).
fn with_pressure_centre(c: Coefficients, x: f64) -> Coefficients {
    let (sin, cos) = det::sin_cos(x);
    let normal = c.lift * cos + c.drag * sin;
    Coefficients { moment: -(0.5 * x / PI) * normal, ..c }
}

/// `(1 − w) a + w b`.
fn mix(a: Coefficients, b: Coefficients, w: f64) -> Coefficients {
    Coefficients {
        lift: a.lift + w * (b.lift - a.lift),
        drag: a.drag + w * (b.drag - a.drag),
        moment: a.moment + w * (b.moment - a.moment),
    }
}

/// An angle wrapped to (−π, π].
pub(crate) fn wrap(a: f64) -> f64 {
    let turns = ((a + PI) / (2.0 * PI)).floor();
    let w = a - turns * 2.0 * PI;
    if w <= -PI { w + 2.0 * PI } else { w }
}

#[cfg(test)]
mod tests;
