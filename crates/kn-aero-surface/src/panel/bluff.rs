//! A circular cylinder in cross-flow (§1.2 item 4): poles, struts, truss chords, cables and slung pipes.
//!
//! By the cross-flow principle the air's velocity splits into its part across the axis, which loads the cylinder with
//! its 2D drag `q_n D L C_Dn(Re_D)`, and its part along the axis, which drags the skin with a flat plate's friction
//! over `π D L` (Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 3 §11). `C_Dn` holds the drag crisis: 1.17 below
//! `Re_D = 2·10⁵`, 0.35 above `4·10⁵`, joined smoothly in `log Re` (Hoerner ch. 3; Achenbach, J. Fluid Mech. 34,
//! 1968). A rough one goes through its crisis sooner and comes out of it with more drag: EN 1991-1-4:2005's figure 7.28,
//! `1.2 + 0.18 lg(10 k/D) / (1 + 0.4 lg(Re/10⁶))` past the crisis and `0.11 / (Re/10⁶)^1.4` in it, for roughness `k`. The cylinder is taken as long; its ends add nothing.

use kn_math::{DVec3, det};
use kn_units::Meters;

use super::{Flow, Wrench, rough_friction};

/// Subcritical and supercritical drag coefficients across the axis.
const DRAG: (f64, f64) = (1.17, 0.35);
/// The drag crisis's start and end Reynolds numbers.
const CRISIS: (f64, f64) = (2.0e5, 4.0e5);
/// Below this squared speed nothing is loaded, (m/s)².
const STILL: f64 = 1e-12;

/// A straight round rod in body axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cylinder {
    /// Its centre, where its force acts.
    pub centre: DVec3,
    /// Its unit axis.
    pub axis: DVec3,
    /// Its length.
    pub length: Meters,
    /// Its diameter.
    pub diameter: Meters,
}

impl Cylinder {
    /// The drag coefficient across the axis at Reynolds number `re` (on the diameter).
    #[must_use]
    pub fn cross_drag(re: f64) -> f64 {
        DRAG.0 + (DRAG.1 - DRAG.0) * Self::crisis(re)
    }

    /// [`Self::cross_drag`] of a cylinder whose roughness is `rough` of its diameter.
    #[must_use]
    pub fn rough_drag(re: f64, rough: f64) -> f64 {
        let smooth = Self::cross_drag(re);
        if rough <= 0.0 {
            return smooth;
        }
        let million = det::max(re, 1e4) / 1e6;
        let past = 1.2 + 0.18 * det::log10(10.0 * rough) / (1.0 + 0.4 * det::log10(million));
        let within = 0.11 / det::pow(million, 1.4);
        det::max(det::min(det::max(past, within), DRAG.0), det::min(smooth, past))
    }

    /// How far through the drag crisis a cylinder at Reynolds number `re` is, 0 before it and 1 past it.
    pub(super) fn crisis(re: f64) -> f64 {
        let (lo, hi) = (det::ln(CRISIS.0), det::ln(CRISIS.1));
        let t = det::clamp((det::ln(re.max(1.0)) - lo) / (hi - lo), 0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }

    /// The air's force and moment on the cylinder, its skin as rough as `rough`.
    pub(super) fn loads(&self, flow: &Flow, rough: Meters) -> Wrench {
        let v = flow.air - flow.spin.cross(self.centre);
        let axial = self.axis * v.dot(self.axis);
        let across = v - axial;
        let (d, l, rho) = (self.diameter.value(), self.length.value(), flow.density.value());
        let mu = flow.viscosity.value().max(1e-12);
        let mut force = DVec3::ZERO;
        let n2 = across.length_squared();
        if n2 > STILL {
            let speed = det::sqrt(n2);
            force += across * (0.5 * rho * speed * d * l * Self::rough_drag(rho * speed * d / mu, rough.value() / d));
        }
        let a2 = axial.length_squared();
        if a2 > STILL {
            let speed = det::sqrt(a2);
            let friction = rough_friction(rho * speed * l / mu, rough.value() / l);
            force += axial * (0.5 * rho * speed * core::f64::consts::PI * d * l * friction);
        }
        Wrench { force, moment: self.centre.cross(force) }
    }
}
