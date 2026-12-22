//! A roller chain on two sprockets (`docs/catalogue/drivetrain.md`, `chain_drive`; ISO 606; decisions §827): it holds its ratio on the average and not from tooth to tooth,
//! wears longer at every pin, jumps teeth when it is long and slack, and snaps.
//!
//! - **Its sprockets are polygons.** A chain leaves a sprocket of `N` teeth at `r cos φ`, `φ` going from `−π/N` to `π/N` as each tooth passes, so its speed
//!   ripples by `1 − cos(π/N)`: 1.4 % off 19 teeth, 7.6 % off 8 (Shigley, *Mechanical Engineering Design*, 10th ed. §17-5).
//! - **It wears at its pins.** Each bends by a tooth's angle going on and coming off a sprocket under the tight side's pull. Archard's law on that, fitted to what
//!   ISO 10823 rates chains by: 3 % longer after 15,000 hours at 20 MPa on its pins, oiled. Dry it wears a hundred times as fast.
//! - **A long chain climbs its teeth.** Its pitch circle grows with it, by `r ε`, and at the tooth's tip there is nothing to hold it. That tip stands `0.625 p − d/2`
//!   over the pitch circle (ISO 606), and so a chain is done at some `200/N` per cent, the workshop rule for large sprockets.
//! - **Its slack side keeps it on.** Along `n` engaged teeth its pull falls by `sin φ / sin(φ + 2π/N)` a tooth (Binder, *Mechanics of the Roller Chain Drive*,
//!   1956), `φ` the pressure angle between a new roller's and a seated one's. What is left at the last tooth the slack side has to hold, by its sag's own
//!   weight or its tensioner; when it cannot, the chain jumps a tooth: it lets go, and its
//!   shafts part by a pitch before it holds again. A long one has fewer teeth with it.

use core::f64::consts::{PI, TAU};

use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, RadiansPerSecond, Seconds};

/// The wear of an oiled pin, m²/N, and how much faster a dry one goes (estimate: makers state a hundredth to a third of the life without oil).
const WEARS: (f64, f64) = (1.64e-16, 100.0);
/// How far a strand stretches at its breaking load, and its damping's time, s (estimates of the class).
const GIVES: (f64, f64) = (0.03, 1e-4);
const G: f64 = 9.806_65;

/// A chain's make (ISO 606).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Links {
    /// Its pitch.
    pub pitch: Meters,
    /// Its rollers' diameter, its pins', and a pin's bearing area, m².
    pub roller: Meters,
    /// Its pins' diameter.
    pub pin: Meters,
    /// A pin's length times its diameter within its bush, m².
    pub bearing: f64,
    /// The least load it breaks at.
    pub strength: Newtons,
    /// Its mass a metre, kg/m.
    pub mass: f64,
}

impl Links {
    /// 12B-1, 3/4 in.
    pub const B12: Self = Self {
        pitch: Meters::new(0.019_05),
        roller: Meters::new(0.012_07),
        pin: Meters::new(0.005_72),
        bearing: 89e-6,
        strength: Newtons::new(28.9e3),
        mass: 1.25,
    };

    /// 08B-1, 1/2 in.
    pub const B08: Self = Self {
        pitch: Meters::new(0.012_70),
        roller: Meters::new(0.008_51),
        pin: Meters::new(0.004_45),
        bearing: 50e-6,
        strength: Newtons::new(17.8e3),
        mass: 0.70,
    };

    /// 16B-2, 1 in, two strands.
    pub const B16_DUPLEX: Self = Self {
        pitch: Meters::new(0.025_40),
        roller: Meters::new(0.015_88),
        pin: Meters::new(0.008_28),
        bearing: 421e-6,
        strength: Newtons::new(106e3),
        mass: 5.4,
    };
}

/// A drive: its links, its sprockets' teeth, driver first, how far apart they stand and the sag its slack side was given.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ChainSpec {
    /// Its links.
    pub links: Links,
    /// Its sprockets' teeth, driver first.
    pub teeth: [f64; 2],
    /// Between its sprockets' centres.
    pub centres: Meters,
    /// The sag of its slack side as it was put on, a share of that.
    pub sag: f64,
}

/// A chain on its sprockets.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Chain {
    /// How it is made.
    pub spec: ChainSpec,
    /// Whether it is oiled.
    pub oiled: bool,
    /// What a tensioner pushes its slack side with.
    pub tensioner: Newtons,
    /// What its weakest link has left of its strength, a share: a cracked one has little.
    pub sound: f64,
    /// How much longer it has worn, a share.
    longer: f64,
    /// The slack side's spare length as it was last taken up, m.
    spare: f64,
    /// Each sprocket's angle within a tooth, rad.
    angles: [f64; 2],
    /// How far its tight side is pulled out, m; under nothing it hangs.
    pulled: f64,
    pull: f64,
    /// How far it still rides over a tooth it is jumping, m, and which way.
    rides: f64,
    jumps: u32,
    snapped: bool,
}

/// What stands on one of its shafts: its inertia, the torque on it, and how that falls for each rad/s it gains.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Loaded {
    /// Its inertia.
    pub inertia: KilogramMetersSquared,
    /// The torque on it but for the chain's.
    pub torque: NewtonMeters,
    /// What that loses a rad/s, N·m·s.
    pub damping: f64,
}

impl Chain {
    /// A new one, oiled, as it was put on.
    #[must_use]
    pub fn new(spec: ChainSpec) -> Self {
        let a = spec.centres.value();
        let sag = spec.sag * a;
        Self {
            spec,
            oiled: true,
            tensioner: Newtons::ZERO,
            sound: 1.0,
            longer: 0.0,
            // A strand of span `a` that sags `f` is `8 f²/3a` longer than it.
            spare: 8.0 * sag * sag / (3.0 * a),
            angles: [0.0; 2],
            pulled: 0.0,
            pull: 0.0,
            rides: 0.0,
            jumps: 0,
            snapped: false,
        }
    }

    /// A sprocket's pitch radius, m.
    fn radius(&self, k: usize) -> f64 {
        let n = self.spec.teeth.get(k).copied().unwrap_or(17.0);
        0.5 * self.spec.links.pitch.value() / libm::sin(PI / n)
    }

    /// Its length, m, by its sprockets and their centres.
    #[must_use]
    pub fn length(&self) -> Meters {
        let [a, b] = self.spec.teeth;
        Meters::new(2.0 * self.spec.centres.value() + 0.5 * (a + b) * self.spec.links.pitch.value())
    }

    /// How much longer it has worn, a share, and where it climbs off its larger sprocket.
    #[must_use]
    pub fn stretch(&self) -> (f64, f64) {
        (self.longer, self.tip() / self.radius(1))
    }

    /// How far a tooth's tip stands over the pitch circle, m.
    fn tip(&self) -> f64 {
        0.625 * self.spec.links.pitch.value() - 0.5 * self.spec.links.roller.value()
    }

    /// Its tight side's pull; under zero its other side's.
    #[must_use]
    pub const fn pull(&self) -> Newtons {
        Newtons::new(self.pull)
    }

    /// The pull that its slack side keeps, and what it would need to keep the chain on its teeth now.
    #[must_use]
    pub fn slack(&self) -> (Newtons, Newtons) {
        let a = self.spec.centres.value();
        let sag = libm::sqrt((0.375 * a * self.slackness()).max(1e-12));
        let hangs = self.spec.links.mass * G * a * a / (8.0 * sag);
        // A tensioner bends its strand and pulls it by what it pushes with.
        (Newtons::new(hangs + self.tensioner.value()), Newtons::new(self.needs(self.pull.abs())))
    }

    /// The spare length its slack side hangs by, m.
    fn slackness(&self) -> f64 {
        self.spare + self.longer * self.length().value()
    }

    /// The slack side's pull that keeps it on under `pull`: the worse of its two sprockets.
    fn needs(&self, pull: f64) -> f64 {
        let [a, b] = [0, 1].map(|k| {
            let n = self.spec.teeth.get(k).copied().unwrap_or(17.0);
            let lean = libm::asin(((self.radius(1) - self.radius(0)) / self.spec.centres.value()).clamp(-0.9, 0.9));
            let wrap = PI + if k == 0 { -2.0 * lean } else { 2.0 * lean };
            // Between a new chain's 35° − 120°/N and a seated roller's 17° − 64°/N.
            let phi = (26.0 - 92.0 / n).to_radians();
            let falls = libm::sin(phi) / libm::sin(phi + TAU / n);
            let climbs = (self.radius(k) * self.longer / self.tip()).min(1.0);
            pull * libm::pow(falls, wrap / TAU * n * (1.0 - climbs))
        });
        a.max(b)
    }

    /// How many teeth it has jumped, and whether it has snapped.
    #[must_use]
    pub const fn harm(&self) -> (u32, bool) {
        (self.jumps, self.snapped)
    }

    /// Takes its slack up again to the sag it was put on with, by moving a shaft out.
    pub fn take_up(&mut self) {
        let a = self.spec.centres.value();
        let sag = self.spec.sag * a;
        self.spare = 8.0 * sag * sag / (3.0 * a) - self.longer * self.length().value();
    }

    /// Puts a new one on.
    pub fn renew(&mut self) {
        let (oiled, tensioner) = (self.oiled, self.tensioner);
        *self = Self { oiled, tensioner, ..Self::new(self.spec) };
    }

    /// The share by which it wears longer for each metre of it that goes by under `pull`, N.
    fn wears(&self, pull: f64) -> f64 {
        let l = self.spec.links;
        let [a, b] = self.spec.teeth;
        // Each pin bends by a tooth's angle at either sprocket as it comes off or on the tight side.
        let slides = 0.5 * l.pin.value() * (TAU / a + TAU / b);
        let dry = if self.oiled { 1.0 } else { WEARS.1 };
        WEARS.0 * dry * pull / l.bearing * slides / l.pitch.value() / self.length().value()
    }

    /// Lets it run on for `time` with its driver at `rate` and its tight side at `pull`, as a history.
    pub fn runs(&mut self, rate: RadiansPerSecond, pull: Newtons, time: Seconds) {
        let gone = rate.value().abs() * self.radius(0) * time.value();
        self.longer += self.wears(pull.value().abs()) * gone;
    }

    /// Goes on by `dt` between its two shafts at `rates`, each with its own `loads`, and gives their rates at the step's end.
    pub fn step(&mut self, rates: [RadiansPerSecond; 2], loads: [Loaded; 2], dt: Seconds) -> [RadiansPerSecond; 2] {
        let h = dt.value();
        let mut arms = [0.0; 2];
        for (k, ((angle, rate), arm)) in self.angles.iter_mut().zip(rates).zip(&mut arms).enumerate() {
            let tooth = TAU / self.spec.teeth.get(k).copied().unwrap_or(17.0);
            *angle = libm::fmod(*angle + h * rate.value(), tooth);
            if *angle < 0.0 {
                *angle += tooth;
            }
            *arm = 0.5 * self.spec.links.pitch.value() / libm::sin(0.5 * tooth) * libm::cos(*angle - 0.5 * tooth);
        }
        let [r1, r2] = arms;
        // Each shaft as it would go without the chain, and how much a newton of its pull moves it.
        let free = |k: usize, sign: f64, r: f64| {
            let (Some(l), Some(w)) = (loads.get(k), rates.get(k)) else { return (0.0, 0.0) };
            let holds = l.inertia.value() + h * l.damping;
            (w.value() + h * l.torque.value() / holds.max(1e-9), sign * h * r / holds.max(1e-9))
        };
        let ((w1, by1), (w2, by2)) = (free(0, -1.0, r1), free(1, 1.0, r2));
        let strand = self.spec.centres.value();
        let k = self.spec.links.strength.value() / (GIVES.0 * strand);
        let c = k * GIVES.1;
        let lost = self.slackness();
        // T = k (x + h x') + c x', x' = r₁ ω₁ − r₂ ω₂ at the step's end: on the tight side, or past its lost motion on the other.
        let goes = r1 * w1 - r2 * w2;
        let eases = r1 * by1 - r2 * by2;
        let taut = |x: f64| (k * (x + h * goes) + c * goes) / (1.0 - (k * h + c) * eases);
        let (ahead, behind) = (taut(self.pulled), taut(self.pulled + lost));
        let pull = if self.snapped || self.rides != 0.0 {
            0.0
        } else if ahead > 0.0 {
            ahead
        } else if behind < 0.0 {
            behind
        } else {
            0.0
        };
        let (w1, w2) = (w1 + by1 * pull, w2 + by2 * pull);
        let gone = h * (r1 * w1 - r2 * w2);
        if self.rides == 0.0 {
            self.pulled += gone;
        } else if (self.rides - gone) * self.rides > 0.0 {
            self.rides -= gone;
        } else {
            // It drops into the next gap.
            self.rides = 0.0;
        }
        self.pull = pull;
        self.longer += self.wears(pull.abs()) * h * w1.abs() * r1;
        self.snapped |= pull.abs() > self.sound * self.spec.links.strength.value();
        let (keeps, needs) = self.slack();
        if !self.snapped && needs.value() > keeps.value() {
            // It climbs out, lets go, and its shafts part by a pitch before it holds again.
            self.jumps += 1;
            self.rides = (self.spec.links.pitch.value() - self.pulled.abs()).max(1e-6) * pull.signum();
            self.pulled = if pull > 0.0 { 0.0 } else { -lost };
        }
        [w1, w2].map(RadiansPerSecond::new)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);
    const SPEC: ChainSpec = ChainSpec { links: Links::B12, teeth: [19.0, 57.0], centres: Meters::new(0.8), sag: 0.02 };

    fn load(inertia: f64, torque: f64, damping: f64) -> Loaded {
        Loaded { inertia: KilogramMetersSquared::new(inertia), torque: NewtonMeters::new(torque), damping }
    }

    /// Its driver held at 30 rad/s by a big wheel and its driven shaft asked 100 N·m: the driven shaft goes at a third of it on the average and ripples; the
    /// tight side pulls 100 N·m over its radius.
    #[test]
    fn it_holds_its_ratio_and_ripples() {
        let mut c = Chain::new(SPEC);
        let mut w = [RadiansPerSecond::new(30.0), RadiansPerSecond::new(10.0)];
        let (mut mean, mut pull, mut least, mut most) = (0.0, 0.0, f64::MAX, 0.0_f64);
        for k in 0..4_800 {
            w = c.step(w, [load(1e4, 100.0 / 3.0, 0.0), load(0.02, -100.0, 0.0)], DT);
            if k >= 2_400 {
                mean += w[1].value() / w[0].value() / 2_400.0;
                pull += c.pull().value() / 2_400.0;
                (least, most) = (least.min(w[1].value()), most.max(w[1].value()));
            }
        }
        let arm = 0.5 * 0.019_05 / (PI / 57.0).sin();
        println!("{mean:.5}, {pull:.1} N, {least:.3} to {most:.3} rad/s");
        assert!((3.0 * mean - 1.0).abs() < 1e-3 && (pull * arm / 100.0 - 1.0).abs() < 0.01);
        assert!((most - least) / 10.0 > 0.01 && (most - least) / 10.0 < 0.06);
        assert_eq!(c.harm(), (0, false));
    }

    /// ISO 10823's life: 15,000 h at its pins' 19.8 MPa and 1,000 r/min on 17 teeth over 57, 120 links or so: 3 % longer. Dry, in 150.
    #[test]
    fn it_lasts_what_it_is_rated_for() {
        for (oiled, hours) in [(true, 15_000.0), (false, 150.0)] {
            let mut c = Chain::new(ChainSpec { teeth: [17.0, 57.0], ..SPEC });
            c.oiled = oiled;
            let rate = RadiansPerSecond::new(1_000.0 * PI / 30.0);
            c.runs(rate, Newtons::new(19.8e6 * 89e-6), Seconds::new(3_600.0 * hours));
            println!("{:.2} % after {hours} h", 100.0 * c.stretch().0);
            assert!((c.stretch().0 / 0.03 - 1.0).abs() < 0.1);
        }
        // The rule for large sprockets: 200/N per cent.
        for n in [70.0, 100.0, 114.0] {
            let c = Chain::new(ChainSpec { teeth: [19.0, n], ..SPEC });
            assert!((c.stretch().1 * n / 2.0 - 1.0).abs() < 0.05, "{}", c.stretch().1);
        }
    }

    /// Jerked with 5 kN, some three times its rating, a new one stays on its teeth by its own weight; 2.5 % longer and slack it jumps; with a tensioner, or its slack
    /// taken up, it holds a while more; and past its strength it snaps and its driven shaft is let go.
    #[test]
    fn a_long_slack_chain_jumps_and_a_weak_one_snaps() {
        let pulled = |longer: f64, tensioner: f64, taken_up: bool, newtons: f64| {
            let mut c = Chain::new(SPEC);
            (c.longer, c.tensioner) = (longer, Newtons::new(tensioner));
            if taken_up {
                c.take_up();
            }
            let arm = c.radius(1);
            let mut w = [RadiansPerSecond::ZERO; 2];
            for _ in 0..240 {
                // Its driven shaft jammed: held by a great inertia.
                w = c.step(w, [load(0.05, newtons * c.radius(0), 2.0), load(1e6, -newtons * arm, 0.0)], DT);
            }
            println!(
                "{longer}, {tensioner} N, {taken_up}: {:?} at {:.0} N, slack {:?}",
                c.harm(),
                c.pull().value(),
                c.slack()
            );
            c.harm()
        };
        assert_eq!(pulled(0.0, 0.0, false, 5e3), (0, false));
        assert!(pulled(0.025, 0.0, false, 5e3).0 > 0);
        assert_eq!(pulled(0.012, 0.0, true, 3e3), (0, false));
        assert_eq!(pulled(0.02, 400.0, false, 3e3), (0, false));
        assert!(pulled(0.0, 5e3, false, 35e3).1);
    }
}
