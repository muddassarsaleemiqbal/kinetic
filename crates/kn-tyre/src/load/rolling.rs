//! Rolling resistance (SAE J2452; Grover, "Modeling of rolling resistance test data", SAE 980251, 1998; Wong,
//! *Theory of Ground Vehicles*, 4th ed., 2008, §1.2; `tyres.md` §2.5):
//!
//! ```text
//! f_rr = f_rr0 (p / p₀)^α_p (F_z / F_z0)^(β_F − 1) (1 + k_v1 |v| + k_v2 v²) φ_T(T_c) φ_sw(v)
//! ```
//!
//! - `α_p = −0.40` passenger, `−0.35` truck and OTR; `β_F = 0.92` (J2452's load exponent, so the force goes as
//!   `F_z^0.92`).
//! - The speed term is Gillespie's linear `1 + V / 160` (V in mph; *Fundamentals of Vehicle Dynamics*, 1992, eq.
//!   10-3): `k_v1 = 1 / (160 mph) = 0.01398 s/m`, `k_v2 = 0`.
//! - `φ_T = exp(−k_T (T_c − 50 °C))` with `k_T = ln(1.30) / 50 K`: cold rubber at 0 °C rolls 30 % harder than warm at
//!   50 °C, the middle of the design's 25–35 % (hysteresis `tan δ`, Pacejka 2012, §1.3).
//! - Standing waves past `v_crit = 1.20 v_rated √(p / p₀)`: `φ_sw = 1 + 12 ((|v| − v_crit) / v_crit)²`.

use kn_units::{Kelvin, MetersPerSecond, Newtons, Pascals};

/// Gillespie's `1 / (160 mph)` in s/m.
pub const GILLESPIE_SPEED: f64 = 1.0 / (160.0 * 0.447_04);

/// The carcass temperature the coefficient is quoted at: 50 °C.
const WARM: f64 = 323.15;

/// A tyre's rolling resistance law.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RollingResistance {
    /// `f_rr0` at the nominal load and pressure, warm, at rest.
    pub coefficient: f64,
    /// The pressure exponent `α_p`.
    pub pressure_exponent: f64,
    /// The load exponent `β_F`.
    pub load_exponent: f64,
    /// `(k_v1, k_v2)`, in s/m and s²/m².
    pub speed: [f64; 2],
    /// The speed symbol's rated speed.
    pub rated: MetersPerSecond,
    /// The nominal load `F_z0`.
    pub nominal_load: Newtons,
    /// The nominal gauge pressure `p₀`.
    pub nominal_pressure: Pascals,
}

impl RollingResistance {
    /// `p / p₀`, no less than a tenth: below it the rim's bottoming carries the tyre, not its air (`tyres.md` §3.1).
    fn inflation(&self, pressure: Pascals) -> f64 {
        let p0 = self.nominal_pressure.value();
        if p0 > 0.0 { (pressure.value() / p0).max(0.1) } else { 1.0 }
    }

    /// The standing-wave onset `1.20 v_rated √(p / p₀)` at gauge pressure `pressure`.
    #[must_use]
    pub fn critical_speed(&self, pressure: Pascals) -> MetersPerSecond {
        MetersPerSecond::new(1.2 * self.rated.value() * libm::sqrt(self.inflation(pressure)))
    }

    /// The coefficient `f_rr` under `load` at `pressure`, rolling at `speed`, the carcass at `carcass`.
    #[must_use]
    pub fn coefficient_at(&self, load: Newtons, pressure: Pascals, speed: MetersPerSecond, carcass: Kelvin) -> f64 {
        let (fz0, p0) = (self.nominal_load.value(), self.nominal_pressure.value());
        let (fz, v) = (load.value(), speed.value().abs());
        if !(fz > 0.0 && fz0 > 0.0 && p0 > 0.0) {
            return 0.0;
        }
        let pr = libm::pow(self.inflation(pressure), self.pressure_exponent);
        let fr = libm::pow(fz / fz0, self.load_exponent - 1.0);
        let sp = 1.0 + self.speed[0] * v + self.speed[1] * v * v;
        let k_t = libm::log(1.3) / 50.0;
        let temp = libm::exp(-k_t * (carcass.value() - WARM));
        let vc = self.critical_speed(pressure).value();
        let wave = if vc > 0.0 && v > vc { 1.0 + 12.0 * ((v - vc) / vc) * ((v - vc) / vc) } else { 1.0 };
        self.coefficient * pr * fr * sp * temp * wave
    }

    /// The resisting force `f_rr F_z`.
    #[must_use]
    pub fn force(&self, load: Newtons, pressure: Pascals, speed: MetersPerSecond, carcass: Kelvin) -> Newtons {
        Newtons::new(self.coefficient_at(load, pressure, speed, carcass) * load.value().max(0.0))
    }
}
