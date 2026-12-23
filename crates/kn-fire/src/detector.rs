//! What finds a fire (`docs/catalogue/safety.md`, `fire_detection`): heads under a ceiling, an eye that sees flames, a cable that melts, and the panel they report to.
//!
//! - **Under the ceiling** a fire's plume runs out as a thin hot jet: Alpert's fits of its warmth and speed (*Fire Technology* 8, 1972), and its smoke in proportion to its warmth,
//!   for both came up in the same gas: [`Jet`].
//! - **A heat head** warms by its response time index, `dT/dt = √u (T_gas − T) / RTI` (Heskestad and Smith, 1976), and calls at a set temperature or a set rate: [`HeatHead`].
//! - **A smoke head** is a box with a light in it that the air has to get into, `L / u` late (Heskestad's entry length, 1.8 m), and it calls by what the light throws aside. Soot takes
//!   in most of what it meets and throws aside a quarter; dust throws aside all, so a head by a dusty road calls with nothing burning, though it takes nearly twenty times the mass: [`SmokeHead`].
//! - **A flame eye** looks for a radiance that flickers as flames do, a few times a second (a pool's puffs come at `1.5 / √D`, Cetegen and Ahmed, *Combustion and Flame* 93, 1993). The
//!   sun and a hot manifold stand still and it lets them pass, until a fan's blades chop them: [`FlameEye`].
//! - **A heat cable** is two wires whose insulation melts at 105 °C. It calls wherever along it that is, once: [`HeatCable`].
//! - **The panel** calls on any of them, and lets the bottles go only on two together, after half a minute for whoever is inside, unless a hand holds it: [`Panel`].

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, PerMeter, Seconds, Watts};

/// What a kilogram of flaming soot hides, m² (Mulholland and Croarkin, *Fire and Materials* 24, 2000), and the share of that it throws aside rather than takes in.
const SOOT: f64 = 8_700.0;
const ASIDE: f64 = 0.25;
/// What a kilogram of road dust throws aside, m²: grains of 10 µm and 2,600 kg/m³, `3 / (ρ d)`.
const DUST: f64 = 115.0;
/// Air's heat, J/(kg·K), and its density times its temperature, kg·K/m³.
const AIR: (f64, f64) = (1_010.0, 353.0);

/// What passes a head.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Jet {
    /// How warm it is.
    pub gas: Kelvin,
    /// How fast it goes.
    pub speed: MetersPerSecond,
    /// The soot in it, and other dust.
    pub soot: KilogramsPerCubicMeter,
    /// See `soot`.
    pub dust: KilogramsPerCubicMeter,
}

impl Jet {
    /// Still, clean air as warm as `air`.
    #[must_use]
    pub const fn still(air: Kelvin) -> Self {
        let none = KilogramsPerCubicMeter::new(0.0);
        Self { gas: air, speed: MetersPerSecond::new(0.0), soot: none, dust: none }
    }

    /// Under a ceiling `high` over a fire of `heat`, `away` from over its middle, in `air`; `sooty` kilograms of soot come with each joule.
    #[must_use]
    pub fn under(heat: Watts, high: Meters, away: Meters, sooty: f64, air: Kelvin) -> Self {
        let (q, h) = (det::max(heat.value(), 0.0) * 1e-3, det::max(high.value(), 0.1));
        let r = det::max(away.value(), 0.0);
        let near = 0.18 * h;
        let warmer = if r <= near {
            16.9 * det::pow(q, 2.0 / 3.0) / det::pow(h, 5.0 / 3.0)
        } else {
            5.38 * det::pow(q / r, 2.0 / 3.0) / h
        };
        let speed = if r <= 0.15 * h {
            0.96 * det::pow(q / h, 1.0 / 3.0)
        } else {
            0.195 * det::pow(q, 1.0 / 3.0) * det::sqrt(h) / det::pow(r, 5.0 / 6.0)
        };
        let (takes, dense) = AIR;
        // A joule let into the gas brings its soot and warms a kilogram of it by 1 / c_p.
        let soot = sooty * takes * warmer * dense / (air.value() + warmer);
        Self {
            gas: Kelvin::new(air.value() + warmer).unwrap_or(air),
            speed: MetersPerSecond::new(speed),
            soot: KilogramsPerCubicMeter::new(soot),
            dust: KilogramsPerCubicMeter::new(0.0),
        }
    }

    /// What a metre of it throws aside of light.
    #[must_use]
    pub fn scatters(&self) -> PerMeter {
        PerMeter::new(ASIDE * SOOT * self.soot.value() + DUST * self.dust.value())
    }
}

/// A heat head.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeatHead {
    /// How slowly it follows the gas, √(m·s).
    pub index: f64,
    /// The temperature it calls at.
    pub at: Kelvin,
    /// The rise it calls at, K/s; none for a plain one.
    pub rises: Option<f64>,
    own: f64,
    calls: bool,
}

impl HeatHead {
    /// A common one: 57 °C, or 8.3 K a minute; an index of 50 (a quick sprinkler's).
    #[must_use]
    pub const fn common(air: Kelvin) -> Self {
        Self { index: 50.0, at: Kelvin::STANDARD_AMBIENT, rises: Some(8.3 / 60.0), own: air.value(), calls: false }
            .set(57.0)
    }

    const fn set(mut self, celsius: f64) -> Self {
        if let Some(at) = Kelvin::from_celsius(celsius) {
            self.at = at;
        }
        self
    }

    /// `dt` in `jet`; whether it calls. It stays called until it is reset.
    pub fn step(&mut self, jet: &Jet, dt: Seconds) -> bool {
        // Still air warms it as a tenth of a metre a second would.
        let speed = det::max(jet.speed.value(), 0.1);
        let share = 1.0 - det::exp(-det::sqrt(speed) * dt.value() / self.index);
        let gains = (jet.gas.value() - self.own) * share;
        self.own += gains;
        self.calls |= self.own >= self.at.value() || self.rises.is_some_and(|r| gains > r * dt.value());
        self.calls
    }

    /// How warm it is itself.
    #[must_use]
    pub fn own(&self) -> Kelvin {
        Kelvin::new(self.own).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Set again.
    pub const fn reset(&mut self) {
        self.calls = false;
    }
}

/// A smoke head: a chamber with a light and an eye that sees what is thrown aside.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SmokeHead {
    /// How much a metre must throw aside for it to call.
    pub at: PerMeter,
    /// How far air goes while its chamber fills.
    pub enters: Meters,
    inside: f64,
    calls: bool,
}

impl Default for SmokeHead {
    /// One that calls at soot hiding 0.083 a metre (2.5 % a foot, as they are commonly marked).
    fn default() -> Self {
        Self { at: PerMeter::new(ASIDE * 0.083), enters: Meters::new(1.8), inside: 0.0, calls: false }
    }
}

impl SmokeHead {
    /// `dt` in `jet`; whether it calls.
    pub fn step(&mut self, jet: &Jet, dt: Seconds) -> bool {
        let speed = det::max(jet.speed.value(), 0.02);
        let share = 1.0 - det::exp(-speed * dt.value() / self.enters.value());
        self.inside += (jet.scatters().value() - self.inside) * share;
        self.calls |= self.inside >= self.at.value();
        self.calls
    }

    /// How near it is to calling, 1 there.
    #[must_use]
    pub fn near(&self) -> f64 {
        self.inside / self.at.value()
    }

    /// Set again, its chamber as it is.
    pub const fn reset(&mut self) {
        self.calls = false;
    }
}

/// How often a burning pool this wide puffs, 1/s.
#[must_use]
pub fn puffs(across: Meters) -> f64 {
    1.5 / det::sqrt(det::max(across.value(), 1e-3))
}

/// An infra-red eye that looks for flames.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FlameEye {
    /// The least radiance falling on it that it sees, W/m²: EN 54-10's class 1 eye finds a 0.1 m² pan of heptane 25 m off, which sends it 6.
    pub least: f64,
    /// The flicker it takes for a flame's, 1/s.
    pub flickers: [f64; 2],
    /// How long it looks before it calls.
    pub looks: Seconds,
    seen: f64,
    calls: bool,
}

impl Default for FlameEye {
    fn default() -> Self {
        Self { least: 5.0, flickers: [1.0, 15.0], looks: Seconds::new(3.0), seen: 0.0, calls: false }
    }
}

impl FlameEye {
    /// `dt` with `flux`, W/m², on it that comes and goes `often` times a second (0 for what stands still); whether it calls.
    pub fn step(&mut self, flux: f64, often: f64, dt: Seconds) -> bool {
        let [slow, quick] = self.flickers;
        let flame = flux >= self.least && (slow..=quick).contains(&often);
        self.seen = if flame { self.seen + dt.value() } else { 0.0 };
        self.calls |= self.seen >= self.looks.value();
        self.calls
    }

    /// Set again.
    pub const fn reset(&mut self) {
        self.calls = false;
        self.seen = 0.0;
    }
}

/// A cable that finds heat all along itself.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeatCable {
    /// Where its insulation melts.
    pub melts: Kelvin,
    /// How slowly it follows the gas, √(m·s): a cable 4 mm thick (an estimate).
    pub index: f64,
    own: f64,
    shorted: bool,
}

impl HeatCable {
    /// An engine bay's, 105 °C.
    #[must_use]
    pub fn engine_bay(air: Kelvin) -> Self {
        Self { melts: Kelvin::from_celsius(105.0).unwrap_or(air), index: 30.0, own: air.value(), shorted: false }
    }

    /// `dt` with the gas at its hottest place at `gas`, moving by `speed`; whether its wires touch. A new cable is the only reset.
    pub fn step(&mut self, gas: Kelvin, speed: MetersPerSecond, dt: Seconds) -> bool {
        let share = 1.0 - det::exp(-det::sqrt(det::max(speed.value(), 0.1)) * dt.value() / self.index);
        self.own += (gas.value() - self.own) * share;
        self.shorted |= self.own >= self.melts.value();
        self.shorted
    }
}

/// Where a panel stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Called {
    /// Nothing.
    #[default]
    Quiet,
    /// One of them calls: a bell.
    Alarm,
    /// Two do: the bottles go in so many seconds.
    Leave(f64),
    /// They have gone.
    Released,
}

/// A fire panel, with its own battery.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Panel {
    /// How many must call together before it lets the bottles go.
    pub together: usize,
    /// How long it gives whoever is inside.
    pub leaves: Seconds,
    /// How long its battery still lasts without the mains.
    pub battery: Seconds,
    /// Where it stands.
    pub called: Called,
}

impl Default for Panel {
    /// Two together, 30 s, and a day's battery.
    fn default() -> Self {
        Self { together: 2, leaves: Seconds::new(30.0), battery: Seconds::new(86_400.0), called: Called::Quiet }
    }
}

impl Panel {
    /// `dt` with these `calls`, the `mains` on, and a hand on its `hold` button. It stays called once it has.
    pub fn step(&mut self, calls: &[bool], mains: bool, hold: bool, dt: Seconds) -> Called {
        if !mains {
            self.battery = Seconds::new(det::max(self.battery.value() - dt.value(), 0.0));
            if self.battery.value() <= 0.0 {
                return self.called;
            }
        }
        let count = calls.iter().filter(|c| **c).count();
        self.called = match self.called {
            Called::Quiet | Called::Alarm if count >= self.together => Called::Leave(self.leaves.value()),
            Called::Quiet if count > 0 => Called::Alarm,
            Called::Leave(_) if hold => Called::Leave(self.leaves.value()),
            Called::Leave(left) if left <= dt.value() => Called::Released,
            Called::Leave(left) => Called::Leave(left - dt.value()),
            other => other,
        };
        self.called
    }

    /// Reset, its bottles changed.
    pub const fn reset(&mut self) {
        self.called = Called::Quiet;
    }
}

#[cfg(test)]
mod tests;
