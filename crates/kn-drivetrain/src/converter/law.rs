//! A converter's torques (Kotwicki, "Dynamic models for torque converter equipped vehicles", SAE 820393, 1982;
//! Naunheimer, Bertsche, Ryborz and Novak, *Automotive Transmissions*, 2nd ed. 2011, ch. 4): with the speed ratio
//! `SR = ω_t / ω_p` (against no less than `ω_floor`), the pump takes `τ_p = −ρ λ(SR) D⁵ ω_p |ω_p|` from its shaft and the turbine gets
//! `τ_t = TR(SR) (−τ_p)`; the stator, on its freewheel, puts `−(τ_p + τ_t)` on the housing.
//!
//! Geometric similarity gives the `D⁵` (§3.1). The curves are dimensionless and set by the design's two parameters,
//! the stall torque ratio `TR₀` and the coupling point `SR_c` where `TR = 1` and the stator freewheels:
//! - `TR(SR) = 1 + (TR₀ − 1)(1 − SR / SR_c)` below `SR_c`, 1 above: the straight torque-ratio line of a three-element
//!   converter's published curves (Naunheimer ch. 4);
//! - `λ(SR) = λ₀ (1 − 0.43 (SR / 0.87)^3.5)` up to `SR` = 0.87, then falling straight to zero at `SR = 1`, the fluid coupling's
//!   slip, and on below zero past it, so a coasting turbine drives the pump back (engine braking). The faster the turbine
//!   turns the more it pumps against the pump, so a converter grips less and less long before its coupling point. The shape is
//!   fitted to the ten points of a car converter's map that MathWorks gives with its Torque Converter block (Powertrain
//!   Blockset), within 9 % in the K-factor up to `SR` = 0.96; a stall ratio of 2.23 falls to one at 0.93 there, and its torque
//!   ratios are on this law's straight line within 2.5 %.
//!
//! The efficiency `SR TR(SR)` must stay at or below 1, or the converter would make energy; [`ConverterLaw::new`]
//! refuses curves whose straight line rises past it (`TR₀² SR_c / (4 (TR₀ − 1)) > 1`).

/// Where the capacity's slow fall gives way to the coupling's straight one, and how much of it is gone there.
const KNEE: f64 = 0.87;
const GONE: f64 = 0.43;

/// A converter's dimensionless curves and size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ConverterLaw {
    /// The torus diameter, m.
    pub diameter: f64,
    /// The oil's density, kg/m³.
    pub density: f64,
    /// The pump's capacity at stall, `λ₀ = τ_p / (ρ ω_p² D⁵)`.
    pub capacity: f64,
    /// The stall torque ratio `TR₀`.
    pub stall_ratio: f64,
    /// The coupling point `SR_c`.
    pub coupling: f64,
    /// The pump speed below which the speed ratio is taken against it, rad/s.
    pub floor: f64,
}

impl ConverterLaw {
    /// A law, or `None` for a size, density or capacity that is not positive and finite, a stall ratio below 1, a
    /// coupling point outside (0, 1), or curves whose efficiency would pass 1.
    #[must_use]
    pub fn new(diameter: f64, density: f64, capacity: f64, stall_ratio: f64, coupling: f64) -> Option<Self> {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        if !(positive(diameter) && positive(density) && positive(capacity) && stall_ratio.is_finite()) {
            return None;
        }
        if stall_ratio < 1.0 || !(coupling > 0.0 && coupling < 1.0) {
            return None;
        }
        // The line's peak efficiency, where it lies below the coupling point.
        if stall_ratio > 1.0 {
            let at = stall_ratio * coupling / (2.0 * (stall_ratio - 1.0));
            if at < coupling && stall_ratio * stall_ratio * coupling / (4.0 * (stall_ratio - 1.0)) > 1.0 {
                return None;
            }
        }
        Some(Self { diameter, density, capacity, stall_ratio, coupling, floor: 1.0 })
    }

    /// The capacity `λ₀` that gives a stall capacity factor `K = ω_p / √τ_p` of `k`, (rad/s)/√(N·m) (SAE J643's
    /// K-factor, in SI), for diameter `d` and density `rho`.
    #[must_use]
    pub fn capacity_for(k: f64, d: f64, rho: f64) -> f64 {
        let den = rho * d.powi(5) * k * k;
        if den > 0.0 { 1.0 / den } else { 0.0 }
    }

    /// The torque ratio at speed ratio `sr`.
    #[must_use]
    pub fn torque_ratio(&self, sr: f64) -> f64 {
        if sr < self.coupling { 1.0 + (self.stall_ratio - 1.0) * (1.0 - sr.max(0.0) / self.coupling) } else { 1.0 }
    }

    /// The pump's capacity at speed ratio `sr`.
    #[must_use]
    pub fn lambda(&self, sr: f64) -> f64 {
        if sr > KNEE {
            return self.capacity * (1.0 - GONE) * (1.0 - sr) / (1.0 - KNEE);
        }
        let s = sr.max(0.0) / KNEE;
        self.capacity * (1.0 - GONE * s * s * s * libm::sqrt(s))
    }

    /// The pump's and turbine's torques at pump speed `p` and turbine speed `t`, N·m.
    #[must_use]
    pub fn torques(&self, p: f64, t: f64) -> (f64, f64) {
        // The turbine's speed the pump's own way round: against a pump turned backward it runs the other way, however fast.
        let sr = t / p.abs().max(self.floor) * if p < 0.0 { -1.0 } else { 1.0 };
        let tau_p = -self.density * self.lambda(sr) * self.diameter.powi(5) * p * p.abs().max(self.floor);
        (tau_p, -self.torque_ratio(sr) * tau_p)
    }

    /// The torques' slopes `∂(τ_p, τ_t) / ∂(ω_p, ω_t)` at `(p, t)` as `[[∂τ_p/∂p, ∂τ_p/∂t], [∂τ_t/∂p, ∂τ_t/∂t]]`, by
    /// central differences a millionth of the speeds wide (the curves have kinks only at `SR_c`, the capacity's knee and the floor).
    #[must_use]
    pub fn slopes(&self, p: f64, t: f64) -> [[f64; 2]; 2] {
        let d = 1e-6 * (1.0 + p.abs().max(t.abs()));
        let (pp, tp) = self.torques(p + d, t);
        let (pm, tm) = self.torques(p - d, t);
        let (pt, tt) = self.torques(p, t + d);
        let (pn, tn) = self.torques(p, t - d);
        let w = 0.5 / d;
        [[(pp - pm) * w, (pt - pn) * w], [(tp - tm) * w, (tt - tn) * w]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// MathWorks's default map of a car's converter: speed ratios, torque ratios and K-factors in (rad/s)/√(N·m).
    const MAP: [(f64, f64, f64); 10] = [
        (0.0, 2.2320, 12.2938),
        (0.50, 1.5462, 12.8588),
        (0.60, 1.4058, 13.1452),
        (0.70, 1.2746, 13.6285),
        (0.80, 1.1528, 14.6163),
        (0.87, 1.0732, 16.2675),
        (0.92, 1.0192, 19.3503),
        (0.94, 0.9983, 22.1046),
        (0.96, 0.9983, 29.9986),
        (0.97, 0.9983, 50.0),
    ];

    /// It grips and multiplies as a mapped converter does: the K-factor within 9 % to a speed ratio of 0.96, the torque ratio within
    /// 2.5 % of it everywhere.
    #[test]
    fn its_curves_are_a_mapped_converters() {
        let (d, rho) = (0.26, 850.0);
        let law = ConverterLaw::new(d, rho, ConverterLaw::capacity_for(12.2938, d, rho), 2.232, 0.93).unwrap();
        for (sr, ratio, k) in MAP {
            let (pump, turbine) = law.torques(200.0, 200.0 * sr);
            let (got, factor) = (-turbine / pump, 200.0 / libm::sqrt(-pump));
            println!("{sr}: {got:.3} of {ratio}, K {factor:.2} of {k}");
            assert!((got / ratio - 1.0).abs() < 0.025, "{sr}: {got} of {ratio}");
            assert!(sr > 0.965 || (factor / k - 1.0).abs() < 0.09, "{sr}: K {factor} of {k}");
        }
    }

    /// Whichever way its pump and its turbine turn, and however much faster the one than the other, it makes heat and never work; and a pump
    /// turned backward under a turbine going forward (a car rolling on with its engine off) is held back, not driven on.
    #[test]
    fn it_never_makes_work_whichever_way_its_shafts_turn() {
        let law = ConverterLaw::new(0.25, 830.0, 2e-3, 2.0, 0.85).unwrap();
        for p in [-300.0, -40.0, -3.0, 3.0, 40.0, 300.0] {
            for t in [-900.0, -290.0, -35.0, -2.0, 0.0, 2.0, 35.0, 290.0, 900.0] {
                let (pump, turbine) = law.torques(p, t);
                assert!(-(pump * p + turbine * t) >= 0.0, "{p} and {t} rad/s: {pump} and {turbine} N·m");
                assert!(p * t > 0.0 || pump * p < 0.0, "{p} and {t} rad/s: {pump} N·m");
            }
        }
    }
}
