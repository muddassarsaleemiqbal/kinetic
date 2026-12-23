//! A surge protector's cartridge: a block of zinc oxide between a phase and earth (IEC 61643-11, class II; IEEE Std C62.62).
//!
//! It passes next to nothing at its working voltage and thousands of amperes at three times that, `I = 1 mA (V / V₁)^α`, so a surge that comes in on the line leaves with the block's own voltage on it and no more. Each surge melts a
//! few of its grain boundaries: its life goes with the current's 3.9th power, fifteen at its nominal current and one at its most, and with it `V₁` sinks, by a tenth over that life (which is when a cartridge counts as worn out). Worn
//! farther it leaks and warms at its working voltage; warm it leaks more; and it runs away, until the solder in its disconnector lets go and its window turns red. A voltage that stays too high, as when a neutral is lost, does the same to a new
//! one within seconds.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Amps, Joules, Kelvin, Ohms, Seconds, Siemens, Volts};

/// The exponent of its law, and the share of its millivolt-ampere voltage that it loses for each kelvin over 25 °C.
const STEEP: f64 = 35.0;
const WARMS: f64 = 5e-4;
/// The exponent of its life in a surge's current, and the share of `V₁` that a whole life takes.
const LIFE: f64 = 3.9;
const SINKS: f64 = 0.10;
/// An 8/20 µs surge's charge over its crest, s.
const LASTS: f64 = 18e-6;
/// What the block and its plates hold, J/K, and give the air round them, W/K (**estimates**: 60 g).
const HOLDS: f64 = 40.0;
const GIVES: f64 = 0.10;
/// Where its solder lets go, K.
const SOLDER: f64 = 393.0;

/// A cartridge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SurgeProtector {
    /// The voltage it passes a milliampere at, new.
    pub level: Volts,
    /// The surge that it takes once.
    pub most: Amps,
    /// Its plates' and its leads' resistance to a surge.
    pub leads: Ohms,
    /// The share of its life that is gone: past 1 it is worn out, and works on for a while.
    worn: f64,
    heat: f64,
    out: bool,
}

/// What a surge left on the line.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Clamped {
    /// The most voltage that what stands behind it saw.
    pub residual: Volts,
    /// The heat the block took.
    pub energy: Joules,
}

impl SurgeProtector {
    /// A class II cartridge for 230 V to earth, 275 V at the most for good: 430 V at a milliampere, 20 kA nominal and 40 kA once, `around` as warm as the air round it.
    #[must_use]
    pub const fn class_two(around: Kelvin) -> Self {
        Self {
            level: Volts::new(430.0),
            most: Amps::new(40e3),
            leads: Ohms::new(0.02),
            worn: 0.0,
            heat: around.value(),
            out: false,
        }
    }

    /// The share of its life that is gone.
    #[must_use]
    pub const fn worn(&self) -> f64 {
        self.worn
    }

    /// Whether its disconnector has let go: its window is red, and nothing is protected.
    #[must_use]
    pub const fn red(&self) -> bool {
        self.out
    }

    /// Its block's temperature.
    #[must_use]
    pub fn heat(&self) -> Kelvin {
        Kelvin::new(self.heat).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Its milliampere's voltage now.
    fn stands(&self) -> f64 {
        self.level.value() * (1.0 - SINKS * self.worn).max(0.3) * (1.0 - WARMS * (self.heat - 298.0)).max(0.3)
    }

    /// A surge of `crest`, 8 µs up and 20 to its half, comes in on the line; nothing if its disconnector has let go.
    pub fn surge(&mut self, crest: Amps) -> Option<Clamped> {
        if self.out {
            return None;
        }
        let amps = crest.value().abs();
        let block = self.stands() * det::pow((amps / 1e-3).max(1.0), 1.0 / STEEP);
        let energy = block * amps * LASTS;
        self.heat += energy / HOLDS;
        self.worn += det::pow(amps / self.most.value(), LIFE);
        Some(Clamped { residual: Volts::new(block + self.leads.value() * amps), energy: Joules::new(energy) })
    }

    /// `dt` at `volts` (RMS) in air at `around`: what it leaks at that voltage, for its place in the network.
    pub fn step(&mut self, volts: Volts, around: Kelvin, dt: Seconds) -> Siemens {
        if self.out {
            self.heat += (around.value() - self.heat) * det::clamp(GIVES / HOLDS * dt.value(), 0.0, 1.0);
            return Siemens::new(0.0);
        }
        let crest = libm::sqrt(2.0) * volts.value().abs();
        // The mean of `|sin|^(α + 1)` over a turn, and no more current than the line's few hundred amperes.
        let share = det::sqrt(2.0 / (PI * (STEEP + 1.0)));
        let amps = 1e-3 * det::pow(crest / self.stands(), STEEP).min(3e5);
        let watts = crest * amps * share;
        self.heat += (watts - GIVES * (self.heat - around.value())) * dt.value() / HOLDS;
        self.out = self.heat > SOLDER;
        Siemens::new(if crest > 1.0 { 2.0 * watts / (crest * crest) } else { 0.0 })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(0.1);

    fn runs(p: &mut SurgeProtector, volts: f64, seconds: u32) -> f64 {
        (0..10 * seconds).fold(0.0, |_, _| p.step(Volts::new(volts), Kelvin::STANDARD_AMBIENT, DT).value())
    }

    /// The standard's duty: fifteen surges of 20 kA, a minute apart, leave it no more than worn out, still in and cool a while later, and under its 1.5 kV each time. It goes on till past thirty, and then runs away at its working voltage.
    #[test]
    fn it_takes_fifteen_at_its_nominal_current() {
        let mut p = SurgeProtector::class_two(Kelvin::STANDARD_AMBIENT);
        assert!(runs(&mut p, 230.0, 60) < 1e-6);
        let mut count = 0;
        let mut worst = 0.0_f64;
        while !p.red() && count < 200 {
            if let Some(c) = p.surge(Amps::new(20e3)) {
                worst = worst.max(c.residual.value());
            }
            runs(&mut p, 230.0, 60);
            count += 1;
            if count == 15 {
                println!("after 15: {:.2} worn, {:.0} °C, {worst:.0} V", p.worn(), p.heat().to_celsius());
                let mut rests = p;
                runs(&mut rests, 253.0, 3_600);
                assert!(!rests.red() && (0.9..1.1).contains(&p.worn()) && worst < 1_500.0 && worst > 900.0);
            }
        }
        println!("red after {count}, {:.2} worn", p.worn());
        assert!((20..60).contains(&count));
    }

    /// With its neutral lost it has the line's 400 V, and lets go within seconds.
    #[test]
    fn a_lost_neutral_burns_it_out() {
        let mut p = SurgeProtector::class_two(Kelvin::STANDARD_AMBIENT);
        let seconds = (1..200).find(|_| {
            runs(&mut p, 400.0, 1);
            p.red()
        });
        println!("{seconds:?} s");
        assert!(seconds.is_some_and(|s| s < 30));
        assert!(p.surge(Amps::new(5e3)).is_none());
    }
}
