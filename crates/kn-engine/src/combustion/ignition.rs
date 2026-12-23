//! Ignition delay, burn rate and the knock integral.
//!
//! - **Diesel ignition delay** (Wolfer 1938, *VDI-Forschungsheft* 392, as tabled by Assanis and others and reprinted in
//!   P. do Carmo Azevedo's dissertation, São João del-Rei, 2014, table 1: 0.44, 1.19 and 4650 K, a bomb of fuel over 50 cetane): `τ = 0.44 p^-1.19 exp(4650 / T)` ms with `p` in atm. Its apparent activation energy,
//!   about 39 kJ/mol, is the cold-valid choice the pre-validation asks for; Hardenberg & Hase (1979), fitted on warm
//!   engines, is almost temperature-blind at 600–650 K. The delay is the integral `∫ dt / τ(p, T_eff) = 1` from the
//!   start of injection (Livengood & Wu 1955), with `T_eff = T − ΔT_evap + ΔT_aid`: the spray's evaporative cooling
//!   and a glow plug's or grid heater's assist. No cetane dependence yet: the law is held until it is fitted to
//!   published cold-start data (`machines-engines.md` §3.2, ENG-08).
//! - **Burn rate** (Wiebe; Heywood 2018, §9.2.4 eq. 9.25): `x_b = 1 − exp(−a ((θ − θ_0)/Δθ)^(m+1))`, `a` = 5. Spark
//!   ignition uses `m` = 2 from the spark; a diesel `m` = 1 from its ignition.
//! - **Knock** (Douaud & Eyzat 1978, SAE 780080; Livengood & Wu 1955): `I = ∫ dt / τ`, `τ = 17.68 ms ·
//!   (ON/100)^3.402 · p^-1.7 · exp(3800 / T_u)` with `p` in atm, integrated from IVC. The end gas is the charge
//!   itself until it starts to burn, then a zone of its own compressed isentropically by the burned gas and losing heat
//!   to the walls at the charge's Woschni rate (`closed`). It autoignites when `I` reaches 1 before it is burned. The
//!   prefactor is as published, not calibrated (decisions §245).

use kn_math::det;

/// One standard atmosphere, Pa.
const ATM: f64 = 101_325.0;
/// Wiebe's efficiency parameter (99.3 % burned at the end of `Δθ`).
const WIEBE_A: f64 = 5.0;

/// Wolfer's diesel ignition delay at `p` (Pa) and `t` (K), s.
#[must_use]
pub fn diesel_delay(p: f64, t: f64) -> f64 {
    0.44e-3 * det::pow((p / ATM).max(1e-3), -1.19) * det::exp(4650.0 / t.max(50.0))
}

/// How much longer today's end gas holds than Douaud and Eyzat's, which they fitted to one research engine in 1978. Set so that a
/// 1.4 l turbocharged, port-injected four on 95 RON at 3,000 rpm and 20 bar has half its charge burnt 33° past the top at its
/// knock limit, as measured (Mirzaeian, doctoral thesis, Politecnico di Torino, 29th cycle, p. 61: fixed cams, 50 °C charge). Its own
/// mixture there, somewhat rich, is not given, so some of this is the fuel's cooling.
const LATER: f64 = 1.65;

/// Douaud and Eyzat's end-gas autoignition delay for octane `ron` at `p` (Pa) and end-gas `t` (K), [`LATER`] times over, s.
#[must_use]
pub fn end_gas_delay(p: f64, t: f64, ron: f64) -> f64 {
    LATER
        * 17.68e-3
        * det::pow(ron / 100.0, 3.402)
        * det::pow((p / ATM).max(1e-3), -1.7)
        * det::exp(3800.0 / t.max(50.0))
}

/// A Wiebe burn: start, duration and shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wiebe {
    /// Start of combustion, rad from firing TDC.
    pub start: f64,
    /// Duration, rad.
    pub duration: f64,
    /// Shape: 1 or 2 (`m`).
    pub shape: u8,
}

impl Wiebe {
    /// The mass fraction burned at `theta`.
    #[must_use]
    pub fn burned(&self, theta: f64) -> f64 {
        if theta <= self.start {
            return 0.0;
        }
        let y = (theta - self.start) / self.duration;
        let power = if self.shape >= 2 { y * y * y } else { y * y };
        1.0 - det::exp(-WIEBE_A * power)
    }
}
