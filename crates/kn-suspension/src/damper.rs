//! Telescopic dampers: a piston with valves in a tube of oil, behind it gas for the room its rod takes
//! (`catalogue/suspension-steering.md`, `damper`).
//!
//! **What holds it.** The oil the piston sweeps has to go through it: by a bleed that is always open, by a stack of shims
//! that lifts off its ports past a crack pressure and further the harder it is pushed, and by the gap round the piston.
//! `Q = C_d A √(2 Δp / ρ)` through each opening, its `C_d` falling as the flow turns laminar, and `Δp b³ π D / (12 μ L)`
//! through the gap (Schickhofer & Antonopoulos, arXiv 2208.06343, eq. 1 to 9, whose damper is the test's). The shims' own
//! mass and the oil's squeeze are left out: they matter past 20 Hz. So a damper rises as the square of its speed while only
//! its bleed is open, and gives way past its crack speed.
//!
//! **Its gas** pushes the rod out, and holds the oil together: the side of the piston that opens falls to nothing at most.
//! A damper squeezed so fast that its low side reaches that cavitates, and holds no harder however much faster it goes. A
//! twin-tube one makes the pressure for it with a second valve in its foot, through which the rod's oil goes out to its
//! reservoir.
//!
//! **Heat.** Its work warms the oil, which thins (`μ = μ₀ e^{C (1/T − 1/T₀)}`), slips round the piston and holds less. Its
//! shell gives that up to the air by the flat-plate rule of thumb `5.7 + 3.8 v` W/(m²·K).
//!
//! **Leaks.** Oil lost past the rod's seal leaves its gas more room, so its pressure falls: it cavitates sooner.

use core::f64::consts::PI;

use kn_units::{CubicMeters, Joules, Kelvin, Meters, MetersPerSecond, Pascals, Seconds, SquareMeters};

use crate::Push;

/// The oil at [`REFERENCE`], and how fast it thins (the arXiv paper's table A3): kg/m³, Pa·s, K.
const DENSITY: f64 = 830.0;
const VISCOSITY: f64 = 0.01;
const REFERENCE: f64 = 288.0;
const THINS: f64 = 3_717.0;
const SWELLS: f64 = 1e-3;
/// Its jets' discharge coefficient, and the Reynolds numbers its bleed's and its shims' flow turns laminar about (the
/// same, §2 and eq. 7 and 8).
const JET: f64 = 0.6;
const LAMINAR: [f64; 2] = [1_000.0, 100.0];
/// The share of its bore's rim that its shims lift along.
const LIFTS: f64 = 0.8;
/// The length of the gap round its piston, over its bore: an estimate.
const LAND: f64 = 0.4;
const AIR: f64 = 101_325.0;
/// Oil's and steel's heat capacity, J/(kg·K).
const OIL_HEAT: f64 = 1_900.0;
const STEEL_HEAT: f64 = 480.0;

/// A stack of shims over its ports.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Valve {
    /// The pressure that starts to lift it.
    pub crack: Pascals,
    /// How much it opens for each pascal past that, m²/Pa.
    pub opens: f64,
    /// Its ports, all it can open.
    pub ports: SquareMeters,
}

/// A damper as it was made.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Damper {
    /// Its bore.
    pub bore: Meters,
    /// Its rod's diameter.
    pub rod: Meters,
    /// Its gas's pressure over a vacuum, at mid-stroke and 15 °C.
    pub pressure: Pascals,
    /// Its gas's volume then.
    pub gas: CubicMeters,
    /// The bleed through its piston.
    pub bleed: SquareMeters,
    /// Its piston's valve pulled out.
    pub rebound: Valve,
    /// And pushed in.
    pub bump: Valve,
    /// A twin-tube damper's foot valve and its bleed.
    pub foot: Option<(Valve, SquareMeters)>,
    /// The gap round its piston.
    pub gap: Meters,
    /// Its seals' friction, N.
    pub friction: f64,
    /// Its body's length, which gives it its shell, its oil and its steel.
    pub body: Meters,
}

/// How a damper is now.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Oil {
    /// Its oil's temperature, its shell's with it.
    pub temperature: Kelvin,
    /// The oil it has lost past its seal.
    pub lost: CubicMeters,
}

impl Oil {
    /// All of it, at `temperature`.
    #[must_use]
    pub const fn full(temperature: Kelvin) -> Self {
        Self { temperature, lost: CubicMeters::new(0.0) }
    }

    fn viscosity(self) -> f64 {
        VISCOSITY * libm::exp(THINS * (1.0 / self.temperature.value().max(150.0) - 1.0 / REFERENCE))
    }

    fn density(self) -> f64 {
        DENSITY / (1.0 + SWELLS * (self.temperature.value() - REFERENCE))
    }
}

/// The ways through a piston or a foot.
struct Way {
    bleed: f64,
    valve: Valve,
    /// Its bore, m, and what goes round it, m³/s for each pascal.
    bore: f64,
    slips: f64,
    density: f64,
    viscosity: f64,
}

impl Way {
    /// The flow through it under `drop`, m³/s.
    fn flow(&self, drop: f64) -> f64 {
        let jet = libm::sqrt(2.0 * drop / self.density);
        let coefficient =
            |across: f64, turns: f64| JET * libm::tanh(2.0 * self.density * jet * across / (self.viscosity * turns));
        let [slow, thin] = LAMINAR;
        let open = (self.valve.opens * (drop - self.valve.crack.value())).clamp(0.0, self.valve.ports.value());
        let hole = libm::sqrt(4.0 * self.bleed / PI);
        let lift = open / (LIFTS * PI * self.bore);
        jet * (coefficient(hole, slow) * self.bleed + coefficient(2.0 * lift, thin) * open) + self.slips * drop
    }

    /// The pressure that drives `flow` through it, and how much more each m³/s more takes.
    fn drop(&self, flow: f64) -> (f64, f64) {
        if flow <= 0.0 {
            return (0.0, 0.0);
        }
        let mut high = 1e3;
        while self.flow(high) < flow && high < 1e9 {
            high *= 4.0;
        }
        let mut low = 0.0;
        for _ in 0..48 {
            let mid = 0.5 * (low + high);
            if self.flow(mid) < flow {
                low = mid;
            } else {
                high = mid;
            }
        }
        let drop = 0.5 * (low + high);
        let by = 1e-3 * drop + 1e-3;
        (drop, 2.0 * by / (self.flow(drop + by) - self.flow((drop - by).max(0.0))).max(1e-15))
    }
}

impl Damper {
    /// Its bore's area and its rod's, m².
    fn areas(&self) -> [f64; 2] {
        [self.bore, self.rod].map(|d| 0.25 * PI * d.value() * d.value())
    }

    /// Its gas pushed in by `squeezed` past mid-stroke, Pa, and how much its rod's push rises by for each metre, N/m.
    fn charge(&self, squeezed: f64, oil: Oil) -> (f64, f64) {
        let [_, rod] = self.areas();
        let room = self.gas.value();
        let left = (room + oil.lost.value() - rod * squeezed).max(0.05 * room);
        let pressure =
            self.pressure.value() * libm::pow(room / left, 1.4) * (oil.temperature.value() / REFERENCE).max(0.1);
        (pressure, 1.4 * pressure * rod * rod / left)
    }

    fn way(&self, valve: Valve, bleed: f64, gap: f64, oil: Oil) -> Way {
        let bore = self.bore.value();
        let viscosity = oil.viscosity();
        let slips = gap * gap * gap * PI / (12.0 * viscosity * LAND);
        Way { bleed, valve, bore, slips, density: oil.density(), viscosity }
    }

    /// Its push, squeezed by `squeezed` past mid-stroke and closing at `closing`, and how much of it is its oil's and its
    /// seals', N: what warms it.
    #[must_use]
    pub fn push(&self, squeezed: Meters, closing: MetersPerSecond, oil: Oil) -> (Push, f64) {
        let [bore, rod] = self.areas();
        let ring = bore - rod;
        let v = closing.value();
        let (gas, stiffness) = self.charge(squeezed.value(), oil);
        let valve = if v > 0.0 { self.bump } else { self.rebound };
        let (drop, slope) = self.way(valve, self.bleed.value(), self.gap.value(), oil).drop(ring * v.abs());
        // Its seals take hold over the first millimetre a second, and let go as it comes to rest: said as a force alone they
        // threw a parked car's wheels back and forth.
        let drag = self.friction / v.abs().max(1e-3);
        let seals = drag * v;
        let (held, damping) = if v > 0.0 {
            // The foot raises the pressure under the piston, which is all its other side can fall from.
            let (raised, more) = match self.foot {
                Some((foot, bleed)) => self.way(foot, bleed.value(), 0.0, oil).drop(rod * v),
                None => (0.0, 0.0),
            };
            let under = gas + raised;
            let (drop, slope) = if drop < under { (drop, slope) } else { (under, 0.0) };
            (raised * rod + drop * ring, more * rod * rod + slope * ring * ring)
        } else {
            (-drop * ring, slope * ring * ring)
        };
        (Push { force: (gas - AIR) * rod + held + seals, stiffness, damping: damping + drag }, held + seals)
    }

    /// Its heat capacity, J/K, and its shell, m²: a tube a tenth of its bore thick round its oil.
    fn mass(&self) -> [f64; 2] {
        let [bore, _] = self.areas();
        let (d, l) = (self.bore.value(), self.body.value());
        let steel = 0.4 * bore * l * 7_850.0;
        [0.8 * bore * l * DENSITY * OIL_HEAT + steel * STEEL_HEAT, PI * 1.2 * d * l]
    }

    /// Warms its oil by `work` over `step` and cools it in `air` that passes at `wind`.
    pub fn warm(&self, oil: &mut Oil, work: Joules, step: Seconds, (air, wind): (Kelvin, MetersPerSecond)) {
        let [heat, shell] = self.mass();
        let gives = (5.7 + 3.8 * wind.value().abs()) * shell;
        // The step's own exact end, however long it is.
        let rise = work.value() / step.value().max(1e-9) / gives;
        let settled = air.value() + rise;
        let left = libm::exp(-gives * step.value() / heat);
        if let Some(now) = Kelvin::new(settled + (oil.temperature.value() - settled) * left) {
            oil.temperature = now;
        }
    }
}

#[cfg(test)]
mod tests;
