//! A long sharp-edged square prism in cross-flow (§1.2): a square boom, post, mast or iced member, whose cross force
//! makes it gallop on a spring (§6.1, AERO-14).
//!
//! As for a cylinder ([`super::Cylinder`]), the air's velocity splits into its part across the axis and its part
//! along it. The part across, of speed `V` at angle `α` from the normal of the reference face (wrapped to ±45°, the
//! square's symmetry), loads the prism with drag `q h L C_D` along the flow and lift `q h L C_L(α)` across it, `h` the
//! side and `L` the length, at the centre; the part along the axis drags the four faces' skin like a flat plate.
//!
//! - **Drag** is held at the face-on 2.0 at every angle (Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 3; Blevins,
//!   *Flow-Induced Vibration*, 2nd ed., 1990, ch. 4). The sharp corners fix where the flow separates, so it changes
//!   little with the Reynolds number.
//! - **Lift** to 13.5° is Parkinson & Smith's measured cross force on the wind-fixed axis,
//!   `C_Fy = A₁ t − A₃ t³ + A₅ t⁵ − A₇ t⁷` with `t = tan α` and `A = 2.69, 168, 6270, 59 900` (Parkinson & Smith,
//!   *The square prism as an aeroelastic non-linear oscillator*, Q. J. Mech. Appl. Math. 17, 1964; Blevins ch. 4),
//!   turned into lift across the relative flow, `C_L = −C_Fy cos α − C_D tan α`. Its slope at zero is
//!   `−(A₁ + C_D)`, so Den Hartog's `dC_L/dα + C_D = −A₁ < 0` holds and a sprung prism gallops past
//!   `U = 4 m ζ ω / (ρ h L A₁)` (Den Hartog, *Mechanical Vibrations*, 4th ed., 1956).
//! - **Past 13.5°**, where that lift is lowest, it is taken down in a straight line to zero at 45°, where the flow
//!   meets a corner and the square's symmetry leaves it no lift. The two join over ±1.5° by a smoothstep. The line is
//!   a choice, not a measurement: the fit holds to about 15°, and galloping starts, and its first limit cycle lives,
//!   below that.
//!
//! The model is quasi-steady: vortex shedding (Strouhal number 0.13) and the prism's own twist (torsional galloping)
//! are left out, and the force has no moment about the centre. Rounded edges and other rectangles wait.

use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use kn_math::{DVec3, det};
use kn_units::{Meters, Radians};

use super::{Flow, Wrench, rough_friction};
use crate::Coefficients;

/// Parkinson & Smith's cross-force coefficients `A₁, A₃, A₅, A₇`.
const CROSS: [f64; 4] = [2.69, 168.0, 6270.0, 59_900.0];
/// The face-on drag coefficient, held at every angle.
const DRAG: f64 = 2.0;
/// The angle where the fit's lift is lowest, rad (13.5°).
const PEAK: f64 = 13.5 * PI / 180.0;
/// Half the width of the join there, rad (1.5°).
const BLEND: f64 = 1.5 * PI / 180.0;
/// Below this squared speed nothing is loaded, (m/s)².
const STILL: f64 = 1e-12;

/// A straight sharp-edged square bar in body axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Prism {
    /// Its centre, where its force acts.
    pub centre: DVec3,
    /// Its unit axis.
    pub axis: DVec3,
    /// The outward normal of one of its faces, across the axis; the angle of attack is measured from it.
    pub face: DVec3,
    /// Its length.
    pub length: Meters,
    /// The width of each face.
    pub side: Meters,
}

impl Prism {
    /// Lift and drag across the axis at angle `alpha` from a face's normal (any angle); lift is along
    /// `axis × flow`, and the moment is zero.
    #[must_use]
    pub fn coefficients(alpha: Radians) -> Coefficients {
        let a = alpha.value();
        let wrapped = a - ((a + FRAC_PI_4) / FRAC_PI_2).floor() * FRAC_PI_2;
        let x = wrapped.abs();
        let far = fit_lift(PEAK) * det::max(FRAC_PI_4 - x, 0.0) / (FRAC_PI_4 - PEAK);
        let w = smoothstep((x - (PEAK - BLEND)) / (2.0 * BLEND));
        let lift = if w >= 1.0 { far } else { fit_lift(x) + w * (far - fit_lift(x)) };
        Coefficients { lift: if wrapped < 0.0 { -lift } else { lift }, drag: DRAG, moment: 0.0 }
    }

    /// The air's force and moment on the prism.
    pub(super) fn loads(&self, flow: &Flow, rough: Meters) -> Wrench {
        let v = flow.air - flow.spin.cross(self.centre);
        let axial = self.axis * v.dot(self.axis);
        let across = v - axial;
        let (h, l, rho) = (self.side.value(), self.length.value(), flow.density.value());
        let mut force = DVec3::ZERO;
        let n2 = across.length_squared();
        if n2 > STILL {
            let d = across / det::sqrt(n2);
            let first =
                (self.face - self.axis * self.face.dot(self.axis)).normalize_or(self.axis.any_orthonormal_vector());
            let second = self.axis.cross(first);
            let c = Self::coefficients(Radians::new(det::atan2(d.dot(second), d.dot(first))));
            force += (self.axis.cross(d) * c.lift + d * c.drag) * (0.5 * rho * n2 * h * l);
        }
        let a2 = axial.length_squared();
        if a2 > STILL {
            let speed = det::sqrt(a2);
            let friction = rough_friction(rho * speed * l / flow.viscosity.value().max(1e-12), rough.value() / l);
            force += axial * (0.5 * rho * speed * 4.0 * h * l * friction);
        }
        Wrench { force, moment: self.centre.cross(force) }
    }
}

/// Parkinson & Smith's cross force as lift across the relative flow at `x` (0 to 45°).
fn fit_lift(x: f64) -> f64 {
    let [a1, a3, a5, a7] = CROSS;
    let t = det::tan(x);
    let t2 = t * t;
    let cross = t * (a1 - t2 * (a3 - t2 * (a5 - t2 * a7)));
    -cross * det::cos(x) - DRAG * t
}

/// `3t² − 2t³`, clamped to 0 below and 1 above.
fn smoothstep(t: f64) -> f64 {
    let t = det::clamp(t, 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
