//! A rubber belt's gearbox that shifts itself, as scooters, snowmobiles and small buggies have (`docs/catalogue/gearboxes.md`, `gearbox_cvt`'s
//! small-vehicle preset; decisions §828): rollers that fly out in the front pulley, a spring and a cam at the back one, and shoes that fly out against a drum. (A car's, whose
//! pump clamps its push-belt, is [`crate::gearbox::Cvt`].)
//!
//! - **Its belt** goes round both pulleys at a fixed length, `L = 2C + π (r₁ + r₂) + (r₁ − r₂)²/C`: what one gains the other gives.
//! - **In front** six rollers of mass `m` press the sheaves together by `m ω² ρ dρ/dz`: their ramp's lean, steep at first and flat at the end, is what they
//!   gain in radius for the pulley's closing. Heavier ones shift up sooner.
//! - **At the back** a spring does, and a cam that half of the torque goes over: `F = k z + T / (2 r tan λ)`. So it shifts down by itself under load.
//! - **A V-belt** pulled with the mean tension `T̄` over the wrap `θ` parts its sheaves with `F = θ T̄ / (2 tan(β/2 + φ))`, `φ` what of its friction holds it from
//!   sliding in. It stands where both pulleys' tensions meet, the driver asking some more under load (Worley, *Design of adjustable-speed V-belt drives*, SAE
//!   1955), and it creeps toward that as fast as it turns (Shafai's law, as Carbone, Mangialardi and Mantriota give it, *J. Mech. Des.* 2005).
//! - **What it can pull** is Euler's with the groove's wedge, as in [`crate::belt`]: `2 T̄ tanh(μ θ / (2 sin β/2))`. Past that it slips, burns and glazes. A worn
//!   belt is narrower and sits deeper in front, so it never comes to its highest gear.

use core::f64::consts::PI;

use kn_units::{Kelvin, Kilograms, Meters, NewtonMeters, Newtons, Radians, RadiansPerSecond, Seconds};

use crate::chain::Loaded;

/// Rubber's friction on a sheave, new, glazed, and what of it is left wet; and the share of it that holds the belt from sliding in as it stands (estimates).
const GRIPS: (f64, f64) = (0.35, 0.16);
const WET: f64 = 0.45;
const HOLDS: f64 = 0.2;
/// How much more the driver asks at the most it can pull (Worley's curves, between 1.2 and 1.5).
const ASKS: f64 = 0.3;
/// The share of its speed it creeps by at that most.
const CREEPS: f64 = 0.03;
/// How far it moves out a radian of the driver's turning with nothing against it, m (estimate: full throttle shifts one down in half a second).
const SHIFTS: f64 = 1.6e-4;
/// Its heat's share: what it holds, J/K, and what the case's draught takes, W/K; where its skin glazes, °C, and how long that takes, s (estimates).
const HEAT: (f64, f64) = (260.0, 4.5);
const GLAZES: (f64, f64) = (130.0, 25.0);
/// The width it loses a joule that it creeps or slips away, m: 1.5 mm in the 20,000 km that makers give one; and the rise that doubles that over 80 °C, K.
const WEARS: (f64, f64) = (1.6e-11, 15.0);
/// The width a belt has lost when it parts, m (makers have it changed at 1.5 mm).
const PARTS: f64 = 4e-3;
/// How long it takes to run dry, s.
const DRIES: f64 = 20.0;

/// How one is made.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VariatorSpec {
    /// Between its shafts, and the belt's length at its cords.
    pub centres: Meters,
    /// The belt's length at its cords.
    pub length: Meters,
    /// The front pulley's least and greatest pitch radius.
    pub front: [Meters; 2],
    /// Half of the groove's angle.
    pub groove: Radians,
    /// The rollers' mass together.
    pub rollers: Kilograms,
    /// Where they start from the shaft, and what they gain in radius for the sheave's closing, first and last.
    pub start: Meters,
    /// What they gain in radius for each metre the sheave closes, at its start and its end.
    pub ramp: [f64; 2],
    /// The back spring's push with the pulley shut, and what it gains a metre, N/m.
    pub spring: (Newtons, f64),
    /// The cam's radius and its lean to the shaft.
    pub cam: (Meters, Radians),
}

impl VariatorSpec {
    /// A 150 cm³ scooter's: a belt 20 mm wide and 0.82 m long, 11 g rollers (estimates of the class).
    pub const SCOOTER: Self = Self {
        centres: Meters::new(0.285),
        length: Meters::new(0.8163),
        front: [Meters::new(0.022), Meters::new(0.044)],
        groove: Radians::new(0.261_799),
        rollers: Kilograms::new(0.066),
        start: Meters::new(0.026),
        ramp: [1.65, 0.75],
        spring: (Newtons::new(500.0), 20e3),
        cam: (Meters::new(0.020), Radians::new(0.70)),
    };

    /// The back pulley's radius with the front's at `r`, m.
    fn back(&self, r: f64) -> f64 {
        // L = 2C + π (r + s) + (r − s)²/C, from below, in s.
        let c = self.centres.value();
        let spare = self.length.value() - 2.0 * c - PI * r;
        (0..6).fold(spare / PI, |s, _| s - (PI * s + (r - s) * (r - s) / c - spare) / (PI - 2.0 * (r - s) / c))
    }
}

/// One at work.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Variator {
    /// How it is made.
    pub spec: VariatorSpec,
    /// How wet its belt is, 0 to 1.
    pub wet: f64,
    /// The front pulley's pitch radius, m.
    at: f64,
    /// The width its belt has lost, m, and how glazed it is.
    worn: f64,
    glazed: f64,
    celsius: f64,
    /// What it pulled at the last step, N, and the share of what it could.
    pull: f64,
    share: f64,
    slips: bool,
}

impl Variator {
    /// A new one at its lowest gear, in air at `air`.
    #[must_use]
    pub fn new(spec: VariatorSpec, air: Kelvin) -> Self {
        let at = spec.front[0].value();
        let celsius = air.value() - 273.15;
        Self { spec, wet: 0.0, at, worn: 0.0, glazed: 0.0, celsius, pull: 0.0, share: 0.0, slips: false }
    }

    /// Its ratio: the front pulley's turns for one of the back's.
    #[must_use]
    pub fn ratio(&self) -> f64 {
        self.spec.back(self.at) / self.at
    }

    /// The pitch radii of its two pulleys.
    #[must_use]
    pub fn radii(&self) -> [Meters; 2] {
        [Meters::new(self.at), Meters::new(self.spec.back(self.at))]
    }

    /// What its belt pulls with, and the share of what it could.
    #[must_use]
    pub const fn pull(&self) -> (Newtons, f64) {
        (Newtons::new(self.pull), self.share)
    }

    /// Whether its belt slips.
    #[must_use]
    pub const fn slips(&self) -> bool {
        self.slips
    }

    /// Its belt: the width it has lost, how glazed it is, 0 to 1, and its temperature, °C.
    #[must_use]
    pub const fn belt(&self) -> (Meters, f64, f64) {
        (Meters::new(self.worn), self.glazed, self.celsius)
    }

    /// Whether its belt has parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.worn >= PARTS
    }

    /// Wears its belt `more` narrower.
    pub fn wear(&mut self, more: Meters) {
        self.worn = (self.worn + more.value().max(0.0)).min(PARTS);
    }

    /// Puts a new belt on.
    pub fn renew(&mut self) {
        (self.worn, self.glazed) = (0.0, 0.0);
    }

    /// How far the belt sits deeper for its wear, m.
    fn deeper(&self) -> f64 {
        0.5 * self.worn / libm::tan(self.spec.groove.value())
    }

    /// How far the front sheave has closed, m.
    fn closed(&self) -> f64 {
        2.0 * (self.at + self.deeper() - self.spec.front[0].value()).max(0.0) * libm::tan(self.spec.groove.value())
    }

    /// The push of its rollers on the front sheave at `rate`.
    #[must_use]
    pub fn rollers(&self, rate: RadiansPerSecond) -> Newtons {
        let [low, high] = self.spec.front.map(Meters::value);
        let all = 2.0 * (high - low) * libm::tan(self.spec.groove.value());
        let (z, [first, last]) = (self.closed().min(all), self.spec.ramp);
        let gains = first + (last - first) * z / all;
        let out = self.spec.start.value() + z * 0.5 * (first + gains);
        Newtons::new(self.spec.rollers.value() * rate.value() * rate.value() * out * gains)
    }

    /// The wraps of its two pulleys, rad.
    fn wraps(&self) -> [f64; 2] {
        let [r1, r2] = self.radii().map(Meters::value);
        let lean = libm::asin(((r2 - r1) / self.spec.centres.value()).clamp(-0.9, 0.9));
        [PI - 2.0 * lean, PI + 2.0 * lean]
    }

    /// The belt's friction as it is.
    fn grip(&self) -> f64 {
        let (new, old) = GRIPS;
        (new + (old - new) * self.glazed) * (1.0 + (WET - 1.0) * self.wet.clamp(0.0, 1.0))
    }

    /// The back spring's push as it stands, N, and what the cam adds a newton of the belt's pull.
    fn clamps(&self) -> (f64, f64) {
        let r2 = self.spec.back(self.at);
        let opened = 2.0 * (self.spec.back(self.spec.front[0].value()) - r2) * libm::tan(self.spec.groove.value());
        let (preload, rate) = self.spec.spring;
        let (r, lean) = self.spec.cam;
        (preload.value() + rate * opened, r2 / (2.0 * r.value() * libm::tan(lean.value())))
    }

    /// The most its belt pulls, and how many newtons of that each newton on the back sheave gives.
    fn most(&self) -> (f64, f64) {
        let mu = self.grip();
        let half = self.spec.groove.value();
        let [front, back] = self.wraps();
        // T₁ + T₂ of a newton on the back sheave.
        let tensions = 4.0 * libm::tan(half + HOLDS * libm::atan(mu)) / back;
        let gives = tensions * libm::tanh(0.5 * mu * front.min(back) / libm::sin(half));
        let (push, cam) = self.clamps();
        // The cam's push grows with the pull itself.
        (gives * push / (1.0 - gives * cam).max(0.05), gives)
    }

    /// The most its belt pulls as it stands.
    #[must_use]
    pub fn holds(&self) -> Newtons {
        Newtons::new(self.most().0)
    }

    /// Goes on by `dt` between its two shafts at `rates`, each with its own `loads`, in air at `air`, and gives their rates at the step's end.
    pub fn step(
        &mut self,
        rates: [RadiansPerSecond; 2],
        loads: [Loaded; 2],
        air: Kelvin,
        dt: Seconds,
    ) -> [RadiansPerSecond; 2] {
        let h = dt.value();
        let [r1, r2] = self.radii().map(Meters::value);
        let most = self.most().0;
        let [(w1, by1), (w2, by2)] = [(rates[0], loads[0], r1), (rates[1], loads[1], r2)].map(|(w, l, r)| {
            let holds = (l.inertia.value() + h * l.damping).max(1e-9);
            (w.value() + h * l.torque.value() / holds, h * r / holds)
        });
        // The pull at which its creep fits both pulleys at the step's end: r₁ (ω₁ − a₁ P) − r₂ (ω₂ + a₂ P) = c |v| P / P_max.
        let v = 0.5 * (r1 * w1 + r2 * w2).abs() + 0.05;
        let wants = (r1 * w1 - r2 * w2) / (r1 * by1 + r2 * by2 + CREEPS * v / most);
        let pull = if self.parted() { 0.0 } else { wants.clamp(-most, most) };
        let (w1, w2) = (w1 - by1 * pull, w2 + by2 * pull);
        (self.pull, self.share, self.slips) = (pull, pull.abs() / most, wants.abs() > most && !self.parted());
        self.heat(pull * (r1 * w1 - r2 * w2), v, air.value() - 273.15, h);
        self.shift(w1, h);
        [w1, w2].map(RadiansPerSecond::new)
    }

    /// What `lost` watts do to its belt.
    fn heat(&mut self, lost: f64, v: f64, air: f64, h: f64) {
        let (holds, loses) = HEAT;
        let to = air + lost.max(0.0) / loses;
        self.celsius = to + (self.celsius - to) * libm::exp(-h * loses / holds);
        if self.celsius > GLAZES.0 {
            self.glazed += (1.0 - self.glazed) * (1.0 - libm::exp(-h / GLAZES.1));
        }
        let faster = libm::pow(2.0, ((self.celsius - 80.0) / WEARS.1).clamp(0.0, 10.0));
        self.worn = (self.worn + WEARS.0 * faster * lost.max(0.0) * h).min(PARTS);
        if v > 1.0 {
            self.wet *= libm::exp(-h / DRIES);
        }
    }

    /// Moves its belt toward where its pulleys agree.
    fn shift(&mut self, w1: f64, h: f64) {
        let (push, cam) = self.clamps();
        let [front, back] = self.wraps();
        let against = (push + cam * self.pull) * front / back * (1.0 + ASKS * self.share * self.pull.signum());
        let out = self.rollers(RadiansPerSecond::new(w1)).value() / against.max(1.0) - 1.0;
        let [low, high] = self.spec.front.map(Meters::value);
        self.at = (self.at + SHIFTS * w1.abs() * h * out.clamp(-1.0, 1.0)).clamp(low, high - self.deeper());
    }
}

/// Shoes that fly out against a drum.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shoes {
    /// Their mass together, and where it goes round.
    pub mass: Kilograms,
    /// Where their mass goes round, and the drum's radius.
    pub radii: [Meters; 2],
    /// The speed at which their springs let them touch.
    pub touches: RadiansPerSecond,
    /// Their lining's friction.
    pub friction: f64,
}

impl Shoes {
    /// A 150 cm³ scooter's (estimates of the class).
    pub const SCOOTER: Self = Self {
        mass: Kilograms::new(0.50),
        radii: [Meters::new(0.045), Meters::new(0.0625)],
        touches: RadiansPerSecond::new(125.0),
        friction: 0.35,
    };

    /// The torque they pass at most at `rate`: `μ m (ω² − ω₀²) ρ R`.
    #[must_use]
    pub fn holds(&self, rate: RadiansPerSecond) -> NewtonMeters {
        let [at, drum] = self.radii.map(Meters::value);
        let (w, w0) = (rate.value(), self.touches.value());
        NewtonMeters::new(self.friction * self.mass.value() * (w * w - w0 * w0).max(0.0) * at * drum)
    }
}

#[cfg(test)]
mod tests {
    use kn_units::KilogramMetersSquared;

    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);
    const AIR: Kelvin = Kelvin::STANDARD_AMBIENT;

    fn load(inertia: f64, torque: f64, damping: f64) -> Loaded {
        Loaded { inertia: KilogramMetersSquared::new(inertia), torque: NewtonMeters::new(torque), damping }
    }

    /// Held at `rpm` with `torque` on the front shaft for some seconds: where it has shifted to, and whether it slips.
    fn held(mut v: Variator, rpm: f64, torque: f64) -> Variator {
        let mut w = [RadiansPerSecond::new(rpm * PI / 30.0); 2];
        w[1] = RadiansPerSecond::new(w[0].value() / v.ratio());
        for _ in 0..1_200 {
            // The front held at its speed by a great wheel, the back one braked by what comes through.
            let (back, near) = (torque * v.ratio(), w[1].value().max(1.0));
            let brake = load(0.01, -back * w[1].value() / near, back / near);
            w = v.step(w, [load(1e3, torque, 0.0), brake], AIR, DT);
        }
        v
    }

    /// Its belt's length holds: from 2.5 to 0.78.
    #[test]
    fn its_pulleys_trade_radius_at_one_length() {
        let s = VariatorSpec::SCOOTER;
        for r in [0.022, 0.030, 0.044] {
            let b = s.back(r);
            let l = 2.0 * 0.285 + PI * (r + b) + (r - b) * (r - b) / 0.285;
            println!("{r} with {b:.4}: {:.2}", b / r);
            assert!((l - 0.8163).abs() < 1e-9);
        }
        assert!((s.back(0.022) / 0.022 - 2.5).abs() < 0.05 && (s.back(0.044) / 0.044 - 0.78).abs() < 0.03);
    }

    /// At full throttle, 10 N·m, it stays low to some 6,500 r/min and comes all the way up by 8,000; at a light throttle it is up far sooner, by 5,000.
    /// Rollers a quarter heavier shift it up at lower speeds.
    #[test]
    fn it_shifts_by_speed_and_backs_off_under_load() {
        let new = Variator::new(VariatorSpec::SCOOTER, AIR);
        for t in [2.0, 6.0, 10.0] {
            let at = [3e3, 4e3, 5e3, 6e3, 7e3, 8e3].map(|n| held(new, n, t));
            println!("{t} N·m: {:.2?} {:.2?}", at.map(|v| v.ratio()), at.map(|v| v.pull().1));
        }
        let ratio = |rpm, t| held(new, rpm, t).ratio();
        assert!(ratio(6e3, 10.0) > 2.3 && ratio(8e3, 10.0) < 1.0);
        assert!(ratio(5e3, 2.0) < 1.2);
        let heavy = VariatorSpec { rollers: Kilograms::new(0.0825), ..VariatorSpec::SCOOTER };
        assert!(held(Variator::new(heavy, AIR), 6.5e3, 10.0).ratio() + 0.3 < ratio(6.5e3, 10.0));
    }

    /// Sound, it pulls its engine's 10 N·m in its lowest gear without slipping. With a tired spring, or wet, it slips; and slipping it burns and glazes.
    #[test]
    fn it_slips_with_a_tired_spring_or_wet() {
        let new = Variator::new(VariatorSpec::SCOOTER, AIR);
        println!("holds {:.1} N·m", new.holds().value() * 0.022);
        assert!(!held(new, 5e3, 10.0).slips());
        let tired = VariatorSpec { spring: (Newtons::new(230.0), 12e3), ..VariatorSpec::SCOOTER };
        let v = (0..4).fold(Variator::new(tired, AIR), |v, _| held(v, 5e3, 10.0));
        println!("tired: {:?}", v.belt());
        assert!(v.slips() && v.belt().2 > 130.0 && v.belt().1 > 0.02);
        let mut wet = new;
        wet.wet = 1.0;
        assert!(wet.holds().value() * 0.022 < 9.0);
    }

    /// A belt 1.5 mm narrower never comes to the highest gear.
    #[test]
    fn a_worn_belt_loses_its_top_gear() {
        let mut v = Variator::new(VariatorSpec::SCOOTER, AIR);
        let new = held(v, 8e3, 4.0).ratio();
        v.wear(Meters::new(1.5e-3));
        let worn = held(v, 8e3, 4.0).ratio();
        println!("{new:.3} new, {worn:.3} worn");
        assert!(worn > 1.08 * new);
    }

    /// Its shoes touch at 125 rad/s and hold 12 N·m some half as fast again (`μ m (ω² − ω₀²) ρ R`).
    #[test]
    fn its_shoes_take_hold_with_speed() {
        let s = Shoes::SCOOTER;
        assert_eq!(s.holds(RadiansPerSecond::new(120.0)), NewtonMeters::ZERO);
        let at = s.holds(RadiansPerSecond::new(200.0)).value();
        assert!((at - 0.35 * 0.5 * (4e4 - 15_625.0) * 0.045 * 0.0625).abs() < 1e-9);
    }
}
