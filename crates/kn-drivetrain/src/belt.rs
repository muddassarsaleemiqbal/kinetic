//! An engine's accessory belt (`machines-drivetrain.md` §2; `PLAN.md` §17.6a): the ribbed belt off the crank's pulley that turns the water pump, the
//! fan and the alternator by friction, slips when they ask more than it can pull, and wears out by slipping.
//!
//! **What it can pull** (Euler and Eytelwein; Shigley, *Mechanical Engineering Design*, 10th ed. §17-1 and §17-3): round a pulley its tensions stand to
//! each other as `(T₁ − m v²) / (T₂ − m v²) = e^{μ' θ}` at most, `μ' = μ / sin(β/2)` for ribs of angle `β`, and a belt put on with
//! `T₀` keeps `T₁ + T₂ = 2 T₀`. So the most it pulls with is
//!
//! ```text
//! F = 2 (T₀ − m v²) tanh(μ' θ / 2)
//! ```
//!
//! less the faster it runs, since the rim's own pull lifts it off its pulleys.
//!
//! **Slipping,** its accessories turn at the share `s` of their speed at which they ask what it pulls. A fan's and a pump's torque go as the speed squared, an
//! alternator's hardly at all: `F_alt + F_fan s² = F`. With nothing left for the fan it stands and the belt burns on the crank's pulley.
//!
//! **What slip does.** Its heat `F v (1 − s)` goes into the belt, whose skin glazes past 120 °C and grips less for good. It wears by the work it slips
//! away, twice as fast for every 15 K over 80 °C; a worn belt is longer and slacker, and then it parts. Water between it and the pulleys halves its grip until
//! it has run dry. It squeals while it slips.

use kn_units::{Meters, NewtonMeters, Newtons, RadiansPerSecond, Seconds};

/// Sixty degrees' rubber ribs' friction with the grip of 40° grooves, dry, new and glazed, and what is left of it wet (estimates; Shigley gives rubber on steel
/// 0.3 and design tables 0.5 for V-belts with their groove's half angle taken in).
const GRIPS: (f64, f64) = (1.0, 0.45);
const WET: f64 = 0.5;
/// How long it runs until it is dry again, s (estimate).
const DRIES: f64 = 45.0;
/// A belt's heat capacity a metre, J/(m·K), and what the air and the pulleys take from it a metre, W/(m·K), for a six-ribbed one (estimates).
const HEAT: (f64, f64) = (280.0, 18.0);
/// Where its skin glazes, °C, and how long it takes, s; its heat's rate of wear: the reference, °C, and the rise that doubles it, K.
const GLAZES: (f64, f64) = (120.0, 40.0);
const WEARS: (f64, f64) = (80.0, 15.0);
/// The slip's work that wears a metre of it out at that reference, J/m (estimate: a very slack one lasts a day or two of work).
const LASTS: f64 = 3e7;
/// The share of its tension that a belt worn through has lost.
const SLACK: f64 = 0.5;
/// The share of slip under which it only creeps.
const CREEPS: f64 = 0.02;

/// How a belt drive is made.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeltSpec {
    /// The crank's pulley's radius.
    pub pulley: Meters,
    /// The least wrap of any pulley that matters, rad.
    pub wrap: f64,
    /// Its mass a metre, kg/m, and its length.
    pub mass: f64,
    /// Its length.
    pub length: Meters,
    /// The tension it is put on with.
    pub tension: Newtons,
}

/// What its accessories ask, as torques at the crank's pulley were it not slipping.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Asked {
    /// What goes as their speed squared: the fan and the pump.
    pub squared: NewtonMeters,
    /// What hardly goes by it: the alternator.
    pub steady: NewtonMeters,
}

/// A belt as it stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Belt {
    /// How it was made and put on.
    pub spec: BeltSpec,
    /// The share of its tension it was put on with: 1 as it should be.
    pub tightened: f64,
    /// How wet it is, 0 to 1.
    pub wet: f64,
    worn: f64,
    glazed: f64,
    /// Its temperature over the air's, K.
    warmer: f64,
    share: f64,
}

impl Belt {
    /// A new one, tight and dry.
    #[must_use]
    pub const fn new(spec: BeltSpec) -> Self {
        Self { spec, tightened: 1.0, wet: 0.0, worn: 0.0, glazed: 0.0, warmer: 0.0, share: 1.0 }
    }

    /// The most it pulls with at `omega` of the crank.
    #[must_use]
    pub fn pulls(&self, omega: RadiansPerSecond) -> Newtons {
        if self.parted() {
            return Newtons::new(0.0);
        }
        let v = omega.value() * self.spec.pulley.value();
        let tension = self.spec.tension.value() * self.tightened * (1.0 - SLACK * self.worn);
        let (new, old) = GRIPS;
        let grip = (new - (new - old) * self.glazed) * (1.0 - (1.0 - WET) * self.wet.clamp(0.0, 1.0));
        Newtons::new(2.0 * (tension - self.spec.mass * v * v).max(0.0) * libm::tanh(0.5 * grip * self.spec.wrap))
    }

    /// Runs it for `dt` at `omega` of the crank with `asked` of it, in air at `air` °C, and gives the share of their speed its accessories turn at.
    pub fn step(&mut self, omega: RadiansPerSecond, asked: Asked, air: f64, dt: Seconds) -> f64 {
        let (r, h) = (self.spec.pulley.value().max(1e-3), dt.value());
        let v = omega.value().abs() * r;
        let pull = self.pulls(omega).value();
        let (steady, squared) = (asked.steady.value().max(0.0) / r, asked.squared.value().max(0.0) / r);
        self.share = if self.parted() {
            0.0
        } else if steady + squared <= pull {
            1.0
        } else if squared > 0.0 {
            libm::sqrt(((pull - steady) / squared).clamp(0.0, 1.0))
        } else {
            0.0
        };
        let slips = pull.min(steady + squared) * v * (1.0 - self.share);
        let (holds, loses) = HEAT;
        let length = self.spec.length.value().max(1e-3);
        // Towards where the air takes what the slip gives, exactly over the step.
        let settles = slips / (loses * length);
        self.warmer = settles + (self.warmer - settles) * libm::exp(-h * loses / holds);
        let hot = air + self.warmer;
        if hot > GLAZES.0 && slips > 0.0 {
            self.glazed += (1.0 - self.glazed) * (1.0 - libm::exp(-h / GLAZES.1));
        }
        let faster = libm::pow(2.0, (hot - WEARS.0) / WEARS.1);
        self.worn = (self.worn + slips * h * faster / (LASTS * length)).min(1.0);
        if v > 1.0 {
            self.wet *= libm::exp(-h / DRIES);
        }
        self.share
    }

    /// The share of their speed its accessories turned at over the last step.
    #[must_use]
    pub const fn share(&self) -> f64 {
        self.share
    }

    /// Whether it squeals.
    #[must_use]
    pub fn squeals(&self) -> bool {
        !self.parted() && self.share < 1.0 - CREEPS
    }

    /// Whether it has parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.worn >= 1.0
    }

    /// How far worn it is, and how glazed, 0 to 1.
    #[must_use]
    pub const fn worn(&self) -> (f64, f64) {
        (self.worn, self.glazed)
    }

    /// Its temperature over the air's, K.
    #[must_use]
    pub const fn warmer(&self) -> f64 {
        self.warmer
    }

    /// Throws it off its pulleys.
    pub const fn throw(&mut self) {
        self.worn = 1.0;
    }

    /// Puts a new one on, tight.
    pub const fn renew(&mut self) {
        *self = Self::new(self.spec);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn belt() -> Belt {
        let spec = BeltSpec {
            pulley: Meters::new(0.09),
            wrap: 2.5,
            mass: 0.12,
            length: Meters::new(1.8),
            tension: Newtons::new(600.0),
        };
        Belt::new(spec)
    }

    fn asked(steady: f64, squared: f64) -> Asked {
        Asked { squared: NewtonMeters::new(squared), steady: NewtonMeters::new(steady) }
    }

    /// By hand at 200 rad/s: `v = 18 m/s`, `m v² = 38.9 N`, so it pulls `2 (600 − 38.9) tanh(1.25) = 951.9 N`, 85.7 N·m at the crank. Its tensions then stand as
    /// `e^{2.5}` over the rim's own pull. Asked 20 and 120 N·m it turns them at `√((85.7 − 20) / 120) = 0.740` of their speed.
    #[test]
    fn it_slips_where_euler_and_eytelwein_say() {
        let mut b = belt();
        let w = RadiansPerSecond::new(200.0);
        let pull = b.pulls(w).value();
        assert!((pull - 951.9).abs() < 0.1, "{pull} N");
        let rim = 0.12 * 18.0 * 18.0;
        let (tight, slack) = (600.0 + 0.5 * pull - rim, 600.0 - 0.5 * pull - rim);
        assert!((tight / slack / 2.5_f64.exp() - 1.0).abs() < 1e-9);
        let dt = Seconds::new(1.0 / 240.0);
        assert!(b.step(w, asked(20.0, 60.0), 20.0, dt) >= 1.0 && !b.squeals());
        let share = b.step(w, asked(20.0, 120.0), 20.0, dt);
        assert!((share - ((0.09 * pull - 20.0) / 120.0).sqrt()).abs() < 1e-12 && (share - 0.740).abs() < 1e-3);
        assert!(b.squeals());
    }

    /// Slack, it slips, heats and glazes, slips more for it, and parts within hours; a tight one asked the same is as new. Wet, it slips until it has run
    /// dry.
    #[test]
    fn a_slack_belt_burns_itself_out_and_a_wet_one_dries() {
        let (w, dt) = (RadiansPerSecond::new(200.0), Seconds::new(1.0));
        let load = asked(15.0, 45.0);
        let run = |tight: f64, wet: f64, hours: f64| {
            let mut b = belt();
            (b.tightened, b.wet) = (tight, wet);
            let mut t = 0.0;
            while t < 3_600.0 * hours && !b.parted() {
                b.step(w, load, 60.0, dt);
                t += 1.0;
            }
            (b, t / 3_600.0)
        };
        let (tight, _) = run(1.0, 0.0, 10.0);
        assert!(tight.worn() == (0.0, 0.0) && tight.share() >= 1.0);
        let (slack, lasted) = run(0.4, 0.0, 100.0);
        println!("a slack one lasts {lasted:.1} h, {:.0} K over the air, {:?}", slack.warmer(), slack.worn());
        assert!(slack.parted() && (0.1..24.0).contains(&lasted) && slack.worn().1 > 0.5);
        let (wet, _) = run(0.9, 1.0, 1.0 / 3600.0);
        let (dry, _) = run(0.9, 1.0, 0.1);
        assert!(wet.squeals() && !dry.squeals(), "{wet:?} {dry:?}");
    }
}
