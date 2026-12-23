//! A gas turbine with a free power turbine (`docs/catalogue/engines.md`, `gas_turbine`): a helicopter's turboshaft or a turboprop from 100 to 3,000 kW
//! (Saravanamuttoo, Rogers and Cohen, *Gas Turbine Theory*, 6th ed., chapters 2, 3 and 9; Walsh and Fletcher, *Gas Turbine Performance*, 2nd ed.).
//!
//! One shaft carries the compressor and the turbine that drives it, the gas generator; a second turbine behind it, on a shaft of its own, takes what is left in the gas and
//! turns the load. Nothing here is told how fast it idles, spools up or surges:
//!
//! ```text
//! dp₃/dt = γ R T₃/V (ṁ_c − ṁ_b − (ṁ_t − ṁ_f))                     (the air between the compressor and the turbine)
//! ṁ_c from the speed line at p₃/p₁, right of the surge line or reversed   (`air::compressor`)
//! T₄ = T₃ + η_b ṁ_f LHV / ((ṁ_c − ṁ_b) c_p,e)
//! ṁ_t(p₄, T₄, p₄₅) = ṁ_t(p₄₅, T₄₅, p₅)                             (two nozzles in a row; `air::turbine`)
//! J₁ ω₁ dω₁/dt = P_t − P_c − P_a + τ_s ω₁
//! ```
//!
//! - **Sizing.** The two nozzles and the compressor's wheel follow from the engine's rating: its flow, pressure ratio, fuel and speeds at full power, as makers print them. The
//!   parts' efficiencies are **estimates** for this size of engine; the power that comes of them is a check, not an input.
//! - **Surge.** Fuel given faster than the shaft can follow raises `p₃` past what the compressor holds: its flow turns back, the pressure falls out of the front, and it catches
//!   again, some times a second, until the fuel comes off. Low speeds are the worst, so a bleed valve lets air off below nine tenths of full speed, as such engines have.
//! - **Flame.** It lights by its igniter where the mixture burns, and goes out where there is too little fuel or too little air for it (0.4 % and 8 % of the air by mass; estimates).
//! - **Heat.** The first blades follow the gas about them in seconds. Past their limit their metal creeps away, by half as much again for every 25 K, and the turbine loses its efficiency with them: a start
//!   with too little air through it, which burns hot, ruins one in seconds.

use core::f64::consts::PI;

use kn_math::det;

use crate::air::{Compressor, Turbine};
use crate::gas::{CP_AIR, CP_EXHAUST, GAMMA_AIR, GAMMA_EXHAUST, R, orifice};

pub mod control;

pub use control::FuelControl;

/// Kerosene's lower heating value, J/kg, and the share of it a burner gets out.
const HEATS: f64 = 43.1e6;
const BURNS: f64 = 0.98;
/// How much of that a burner loses that is hardly under pressure, and the pressure over the air's outside, a share of it, that takes two thirds of that loss away (estimates).
const COLD: (f64, f64) = (0.45, 0.3);
/// The parts' best efficiencies: compressor, its turbine and the power turbine; and the share of pressure lost in the burner. Estimates.
const PARTS: [f64; 3] = [0.765, 0.85, 0.79];
const BURNER: f64 = 0.04;
/// What its exhaust pipe takes at full flow, a share of the pressure behind it, and what its reduction gear passes on.
const PIPE: f64 = 0.03;
const GEAR: f64 = 0.97;
/// Where on its speed line the compressor works at full power: its flow coefficient at the surge line, there and at choke, and its head without flow, a share of its peak.
const LINE: [f64; 3] = [0.120, 0.141, 0.190];
const SHUTOFF: f64 = 0.4;
/// The gas generator's inertia with a compressor 0.16 m across, kg·m², by its size to the fifth, and what its pumps and bearings take of the full shaft power (estimates).
const INERTIA: f64 = 0.010;
const PUMPS: f64 = 0.02;
/// Seconds of full flow that its air holds: the volume between the wheels.
const HOLDS: f64 = 0.03;
/// The share of its speed the bleed valve starts to open under and is open by, and how much of the full flow it lets off then.
const BLEED: ([f64; 2], f64) = ([0.92, 0.80], 0.10);
/// The least and the most fuel to the air that burns, by mass, and that an igniter lights.
const FLAME: [f64; 2] = [0.004, 0.08];
const LIGHTS: [f64; 2] = [0.010, 0.06];
/// How long the flame outlives its mixture, s: the time gas is in the burner.
const LINGERS: f64 = 0.02;
/// How fast blades follow the gas, 1/s, at full flow; the metal's limit over what it stands at full power, K; how fast it creeps away there, 1/s, and the kelvins that make that half as fast again.
const FOLLOWS: f64 = 1.5;
const LIMIT: f64 = 60.0;
const CREEPS: (f64, f64) = (0.002, 25.0);
/// Hottest its flame gets, K.
const HOTTEST: f64 = 2_400.0;
/// Its own step, s.
const FINE: f64 = 2.0e-4;

/// An engine at full power on a standard day at sea level, as its maker rates it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rating {
    /// Its power at the output, W.
    pub power: f64,
    /// Its air, kg/s, and how many times over the compressor squeezes it.
    pub flow: f64,
    /// See [`Rating::flow`].
    pub ratio: f64,
    /// Its fuel, kg/s.
    pub fuel: f64,
    /// The gas generator's speed and the power turbine's, rad/s.
    pub speeds: [f64; 2],
}

impl Rating {
    /// A light helicopter's, the Allison T63-A-700 (the 250-C18): 236 kW on 1.5 kg/s at 6.2 to 1, 0.424 kg of fuel a kWh, 51,600 and 35,000 rev/min
    /// (Jane's figures as Wikipedia, "Allison Model 250", gives them; it adds 750 °C between the turbines, which is not used here).
    pub const LIGHT: Self = Self {
        power: 236.0e3,
        flow: 1.5,
        ratio: 6.2,
        fuel: 0.0278,
        speeds: [51_600.0 * PI / 30.0, 35_000.0 * PI / 30.0],
    };
}

/// The engine as built.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Built {
    rating: Rating,
    compressor: Compressor,
    /// The compressor's turbine and the power turbine.
    turbines: [Turbine; 2],
    inertia: f64,
    volume: f64,
    /// The gas at the first blades at full power, K.
    hot: f64,
}

/// What it is given for a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feeds {
    /// The air at its intake, Pa and K, and the pressure at its exhaust, Pa.
    pub intake: (f64, f64),
    /// See [`Feeds::intake`].
    pub behind: f64,
    /// Fuel, kg/s.
    pub fuel: f64,
    /// Its starter's torque on the gas generator, N·m.
    pub starter: f64,
    /// Whether its igniter sparks.
    pub igniter: bool,
    /// The power turbine's speed, rad/s.
    pub output: f64,
}

/// What it does.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Does {
    /// The power turbine's torque on its shaft, N·m.
    pub torque: f64,
    /// The air it draws in, kg/s; negative where it surges.
    pub air: f64,
    /// The pressure behind its compressor, Pa.
    pub pressure: f64,
    /// The gas at its first blades and between its turbines, which is the one its pilot reads, K.
    pub gas: [f64; 2],
    /// What goes out of the exhaust, kg/s and K.
    pub exhaust: (f64, f64),
}

/// A turboshaft.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turboshaft {
    built: Built,
    /// The gas generator's speed, rad/s.
    speed: f64,
    /// The pressure behind the compressor, Pa.
    pressure: f64,
    /// Whether its flow has turned back, and how often it has.
    reversed: bool,
    surges: u32,
    /// Whether it burns, and for how long its mixture has not been one that does, s.
    lit: bool,
    failing: f64,
    /// Its first blades' temperature, K, and how much of them is gone.
    blades: f64,
    burnt: f64,
    /// How much of its compressor's blades something has bent.
    bent: f64,
    does: Does,
}

impl Built {
    fn of(rating: Rating) -> Self {
        let [surge, works, choke] = LINE;
        let (p1, t1) = (101_325.0, 288.15);
        let [w1, w2] = rating.speeds;
        let d = det::pow(rating.flow * 2.0 / (p1 / (R * t1) * 0.25 * PI * w1 * works), 1.0 / 3.0);
        let tip = 0.5 * w1 * d;
        let rise = det::pow(rating.ratio, (GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0;
        let y = (works - surge) / (choke - surge);
        let peak = CP_AIR * t1 * rise / (0.5 * tip * tip) / (1.0 - y * y);
        let compressor = Compressor {
            diameter: d,
            psi_peak: peak,
            psi_shutoff: SHUTOFF * peak,
            phi_surge: surge,
            phi_choke: choke,
            phi_best: works,
            eta_max: PARTS[0],
        };
        // Down the engine at full power.
        let t3 = t1 * (1.0 + rise / PARTS[0]);
        let gas = rating.flow + rating.fuel;
        let t4 = t3 + BURNS * rating.fuel * HEATS / (gas * CP_EXHAUST);
        let p4 = rating.ratio * p1 * (1.0 - BURNER);
        let needs = rating.flow * CP_AIR * (t3 - t1) + PUMPS * rating.power;
        let drop = needs / (gas * CP_EXHAUST);
        let k = GAMMA_EXHAUST / (GAMMA_EXHAUST - 1.0);
        let p45 = p4 * det::pow(1.0 - drop / (PARTS[1] * t4), k);
        let t45 = t4 - drop;
        let passes = |p: f64, t: f64, to: f64| gas / orifice(1.0, p, t, to, t, GAMMA_EXHAUST);
        let wheel = |w: f64, t: f64, ratio: f64, eta: f64| {
            // The wheel whose rim goes at its best share of the gas's speed.
            let c = det::sqrt(2.0 * CP_EXHAUST * t * (1.0 - det::pow(ratio, 1.0 / k)));
            (2.0 * 0.7 * c / w, eta)
        };
        let turbine = |(diameter, eta_max): (f64, f64), area: f64| Turbine {
            diameter,
            area,
            variable: false,
            wastegate: 0.0,
            eta_max,
            bsr_best: 0.7,
        };
        let turbines = [
            turbine(wheel(w1, t4, p45 / p4, PARTS[1]), passes(p4, t4, p45)),
            turbine(wheel(w2, t45, p1 * (1.0 + PIPE) / p45, PARTS[2]), passes(p45, t45, p1 * (1.0 + PIPE))),
        ];
        let size = d / 0.16;
        Self {
            rating,
            compressor,
            turbines,
            inertia: INERTIA * size.powi(5),
            volume: HOLDS * rating.flow * R * t3 / (rating.ratio * p1),
            hot: t4,
        }
    }
}

impl Turboshaft {
    /// One of `rating`, cold and still.
    #[must_use]
    pub fn new(rating: Rating) -> Self {
        Self {
            built: Built::of(rating),
            speed: 0.0,
            pressure: 101_325.0,
            reversed: false,
            surges: 0,
            lit: false,
            failing: 0.0,
            blades: 288.15,
            burnt: 0.0,
            bent: 0.0,
            does: Does::default(),
        }
    }

    /// Its rating.
    #[must_use]
    pub const fn rating(&self) -> &Rating {
        &self.built.rating
    }

    /// Its gas generator's speed, a share of full.
    #[must_use]
    pub fn spins(&self) -> f64 {
        self.speed / self.built.rating.speeds[0]
    }

    /// Whether it burns.
    #[must_use]
    pub const fn lit(&self) -> bool {
        self.lit
    }

    /// How often its flow has turned back.
    #[must_use]
    pub const fn surges(&self) -> u32 {
        self.surges
    }

    /// Its first blades' temperature, K, and how much of them is gone.
    #[must_use]
    pub const fn blades(&self) -> (f64, f64) {
        (self.blades, self.burnt)
    }

    /// What it did last.
    #[must_use]
    pub const fn does(&self) -> &Does {
        &self.does
    }

    /// Something went down its intake and bent `share` of its compressor's blades.
    pub const fn swallow(&mut self, share: f64) {
        self.bent = (self.bent + share).clamp(0.0, 1.0);
    }

    /// `dt` s on with `feeds`.
    pub fn step(&mut self, feeds: &Feeds, dt: f64) -> Does {
        let mut left = dt.max(0.0);
        let mut sum = Does::default();
        while left > 0.0 {
            let h = if left < 1.5 * FINE { left } else { FINE };
            left -= h;
            let d = self.fine(feeds, h);
            let share = h / dt;
            sum.torque += d.torque * share;
            sum.air += d.air * share;
            sum.exhaust.0 += d.exhaust.0 * share;
            (sum.pressure, sum.gas, sum.exhaust.1) = (d.pressure, d.gas, d.exhaust.1);
        }
        self.does = sum;
        sum
    }

    /// Its compressor as the blades it has left and its speed make it. Its stages are matched at full speed: slower, the air is squeezed less before each, and the later ones
    /// pass less of it, so its speed lines lie at less flow than its speed alone has them, by the middle stage's density.
    fn compressor(&self) -> Compressor {
        let mut c = self.built.compressor;
        let rise = det::pow(self.built.rating.ratio, (GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0;
        let denser =
            |n: f64| det::pow(1.0 + rise * n * n, GAMMA_AIR / (GAMMA_AIR - 1.0)) / (1.0 + rise * n * n / PARTS[0]);
        let middle = det::sqrt(denser(self.spins()) / denser(1.0));
        (c.phi_surge, c.phi_best, c.phi_choke) = (c.phi_surge * middle, c.phi_best * middle, c.phi_choke * middle);
        Compressor {
            psi_peak: c.psi_peak * (1.0 - 0.4 * self.bent),
            psi_shutoff: c.psi_shutoff * (1.0 - 0.4 * self.bent),
            eta_max: c.eta_max * (1.0 - 0.3 * self.bent),
            ..c
        }
    }

    fn fine(&mut self, feeds: &Feeds, h: f64) -> Does {
        let ((p1, t1), full) = (feeds.intake, self.built.rating);
        let compressor = self.compressor();
        let ratio = self.pressure / p1;
        // On the branch it is on, or over to the other where that ends.
        let air = compressor.flow_at(ratio, self.reversed, self.speed, p1, t1).or_else(|| {
            self.reversed = !self.reversed;
            self.surges += u32::from(self.reversed);
            compressor.flow_at(ratio, self.reversed, self.speed, p1, t1)
        });
        let air = air.unwrap_or(0.0);
        let point = compressor.point(air, self.speed, p1, t1);
        let ([opens, open], lets) = BLEED;
        let bleed = lets * full.flow * ((opens - self.spins()) / (opens - open)).clamp(0.0, 1.0);
        let bleed = bleed * (self.pressure / (full.ratio * 101_325.0)) * f64::from(u8::from(self.pressure > p1));
        // The burner.
        let through = (air - bleed).max(0.0);
        let fuel = self.burn(feeds, through, h);
        let t3 = if air > 0.0 { point.outlet } else { t1.max(self.does.gas[0].min(point.outlet)) };
        let burns = BURNS * (1.0 - COLD.0 * det::exp(-(ratio - 1.0).max(0.0) / COLD.1));
        let heats = burns * fuel * HEATS / ((through + fuel).max(0.02 * full.flow) * CP_EXHAUST);
        let t4 = (t3 + heats).min(HOTTEST);
        let p4 = p1 + (self.pressure - p1) * (1.0 - BURNER * full.ratio / (full.ratio - 1.0));
        let out = self.does.exhaust.0 / full.flow;
        let behind = feeds.behind * (1.0 + PIPE * out * out);
        let (gas, p45, t45, power) = self.expand((p4, t4), behind);
        // The air between the wheels.
        self.pressure += h * GAMMA_AIR * R * t3 / self.built.volume * (air - bleed + fuel - gas);
        self.pressure = self.pressure.max(0.5 * p1);
        let last = self.built.turbines[1].point(p45, t45, behind, feeds.output, 1.0, 0.0);
        let turns = |w: f64| w.max(50.0);
        self.creep(t4, gas, h);
        let pumps = PUMPS * full.power * self.spins();
        let gains = (power - point.power - pumps) / turns(self.speed) + feeds.starter;
        self.speed = (self.speed + h * gains / self.built.inertia).max(0.0);
        let t5 = if gas > 0.0 { t45 - last.power / (gas * CP_EXHAUST).max(1.0) } else { t45 };
        Does {
            torque: GEAR * last.power / turns(feeds.output),
            air,
            pressure: self.pressure,
            gas: [t4, t45],
            exhaust: (gas, t5),
        }
    }

    /// The fuel that burns in `air`, kg/s.
    fn burn(&mut self, feeds: &Feeds, air: f64, h: f64) -> f64 {
        let mixed = feeds.fuel / air.max(1e-6);
        let within = |[lean, rich]: [f64; 2]| mixed > lean && mixed < rich;
        self.failing = if within(FLAME) { 0.0 } else { self.failing + h };
        self.lit = if self.lit { self.failing < LINGERS } else { feeds.igniter && within(LIGHTS) };
        if self.lit { feeds.fuel } else { 0.0 }
    }

    /// The gas through both turbines from `(p, t)` to `behind`: kg/s, the pressure and temperature between them, and the first one's power.
    fn expand(&self, (p4, t4): (f64, f64), behind: f64) -> (f64, f64, f64, f64) {
        if p4 <= behind {
            return (0.0, behind, t4, 0.0);
        }
        let [first, second] = &self.built.turbines;
        let first = Turbine { eta_max: first.eta_max * (1.0 - self.burnt), ..*first };
        let at = |p45: f64| {
            let one = first.point(p4, t4, p45, self.speed, 1.0, 0.0);
            let t45 = if one.wheel > 0.0 { t4 - one.power / (one.wheel * CP_EXHAUST) } else { t4 };
            (one, t45, orifice(second.area, p45, t45, behind, t45, GAMMA_EXHAUST))
        };
        // What the second passes rises with the pressure between them, what the first passes falls.
        let (mut low, mut high) = (behind, p4);
        for _ in 0..18 {
            let middle = 0.5 * (low + high);
            let (one, _, two) = at(middle);
            if two > one.wheel { high = middle } else { low = middle }
        }
        let p45 = 0.5 * (low + high);
        let (one, t45, _) = at(p45);
        (one.wheel, p45, t45, one.power)
    }

    /// The first blades in gas at `t4`, `gas` kg/s of it, for `h` s.
    fn creep(&mut self, t4: f64, gas: f64, h: f64) {
        let share = det::pow((gas / self.built.rating.flow).clamp(0.0, 2.0), 0.8);
        self.blades += (t4 - self.blades) * (1.0 - det::exp(-h * (FOLLOWS * share + 0.02)));
        let over = self.blades - self.built.hot - LIMIT;
        if over > 0.0 {
            self.burnt = (self.burnt + h * CREEPS.0 * det::exp(det::ln(1.5) * (over / CREEPS.1).min(40.0))).min(1.0);
        }
    }
}

#[cfg(test)]
mod tests;
