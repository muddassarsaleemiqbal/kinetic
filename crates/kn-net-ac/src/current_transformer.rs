//! A current transformer (IEC 61869-2, class P): it gives its relay the line's current over its ratio until its core saturates, then, each
//! half wave, only the part before that.
//!
//! Its secondary drives that current through its burden, and the voltage it takes is its core's flux. So a current that would take more than
//! its knee's voltage saturates it. A short circuit does so sooner than its size says: its current starts from nothing, as an inductance's
//! must, and so with a **mean** that dies away over `L/R` of what feeds it, and that mean carries the core's flux to one side.
//!
//! The phasor's wave is made again on the network's own clock, its mean on it, and the core followed along it in sixteenths of a step: its flux
//! grows by `R i dt` up to its knee, and past it the secondary has nothing. Its relay reads the RMS value of the last two half turns.
//!
//! With its secondary **open** nothing works against the line's current, and all of it magnetises the core, which goes from one knee to the other in the instant that the current goes through nothing. The voltage on its two loose ends is that
//! flux's rate: `λ ω Î / i`, `i` what the core draws at its knee. A transformer whose knee is a hundred volts has thousands on them, and its relay sees nothing at all.

use core::f64::consts::PI;

use kn_math::Complex;
use kn_units::{Amps, Ohms, RadiansPerSecond, Seconds, Volts};

/// How long a core's flux to one side takes to drain through its burden, s: some seconds at a closed core's magnetising inductance (the
/// class's order; a gapped core's is shorter).
const DRAINS: f64 = 2.0;
/// How many pieces of a step its core is followed in.
const PARTS: u32 = 16;
/// What a closed core draws at its knee, A of its secondary (**estimate**: IEC 61869-2 asks for less than 0.05 of a class PX's 1 A).
const DRAWS: f64 = 0.03;

/// A current transformer on one line.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CurrentTransformer {
    /// Primary amps to one of its secondary.
    ratio: f64,
    /// The RMS voltage its core saturates at, at its rated frequency, as a flux linkage's peak, V·s.
    knee: f64,
    /// Its secondary's resistance and its relay's and leads'.
    burden: f64,
    /// The primary current's phasor and its mean, A.
    primary: Complex,
    mean: f64,
    /// Its flux, V·s.
    flux: f64,
    clock: f64,
    /// The square of what it gave, integrated over this half turn, A²s, and for how long, s; and its mean over the last.
    half: (f64, f64),
    last: f64,
    seen: f64,
    /// Whether its secondary's loop is open.
    pub open: bool,
}

impl CurrentTransformer {
    /// One of `ratio` whose core saturates at `knee` volts at `rated`, with `burden` in its secondary's loop, its own winding's included.
    #[must_use]
    pub fn new(ratio: f64, knee: Volts, rated: RadiansPerSecond, burden: Ohms) -> Self {
        let knee = libm::sqrt(2.0) * knee.value() / rated.value();
        Self {
            ratio,
            knee,
            burden: burden.value(),
            primary: Complex::ZERO,
            mean: 0.0,
            flux: 0.0,
            clock: 0.0,
            half: (0.0, 0.0),
            last: 0.0,
            seen: 0.0,
            open: false,
        }
    }

    /// The primary current's mean at the last step: what it was short of its new wave when it changed, dying away.
    #[must_use]
    pub const fn mean(&self) -> Amps {
        Amps::new(self.mean)
    }

    /// The most the primary's wave reaches, its mean on it.
    #[must_use]
    pub fn peak(&self) -> Amps {
        Amps::new(libm::sqrt(2.0) * self.primary.abs() + self.mean.abs())
    }

    /// What it tells its relay the line carries (RMS, over its ratio).
    #[must_use]
    pub const fn seen(&self) -> Amps {
        Amps::new(self.seen)
    }

    /// The crest of the voltage between its secondary's ends: nothing much while its loop is closed.
    #[must_use]
    pub fn across(&self, omega: RadiansPerSecond) -> Volts {
        let crest = libm::sqrt(2.0) * self.primary.abs() / self.ratio;
        Volts::new(if self.open { self.knee * omega.value() * crest / DRAWS } else { self.burden * crest })
    }

    /// Goes on by `dt` with `primary` in the line, fed over a circuit whose inductance over its resistance is `lasts`.
    pub fn step(&mut self, primary: Complex, omega: RadiansPerSecond, lasts: Seconds, dt: Seconds) {
        let (omega, dt) = (omega.value(), dt.value());
        let root = libm::sqrt(2.0);
        let wave = |i: Complex, turn: f64| {
            let (sin, cos) = kn_math::det::sin_cos(turn);
            root * (i.re * cos - i.im * sin)
        };
        self.mean += wave(self.primary, self.clock) - wave(primary, self.clock);
        self.primary = primary;
        let h = dt / f64::from(PARTS);
        let fades = libm::exp(-h / kn_math::det::max(lasts.value(), 1e-4));
        for _ in 0..PARTS {
            let i = (wave(primary, self.clock + 0.5 * omega * h) + self.mean) / self.ratio;
            let flux = self.flux + h * self.burden * i;
            // The part of this piece its core was not at its knee for.
            let gives = if flux.abs() > self.knee {
                let room = self.knee - self.flux * flux.signum();
                kn_math::det::clamp(room / kn_math::det::max((flux - self.flux).abs(), 1e-300), 0.0, 1.0)
            } else {
                1.0
            };
            self.flux = kn_math::det::clamp(flux, -self.knee, self.knee) * (1.0 - h / DRAINS);
            self.half.0 += h * gives * i * i;
            self.half.1 += h;
            self.mean *= fades;
            let clock = self.clock + omega * h;
            if libm::floor(clock / PI) > libm::floor(self.clock / PI) {
                let now = self.half.0 / kn_math::det::max(self.half.1, 1e-12);
                self.seen = self.ratio * libm::sqrt(0.5 * (self.last + now));
                (self.last, self.half) = (now, (0.0, 0.0));
            }
            self.clock = libm::fmod(clock, 2.0 * PI);
        }
        if self.open {
            (self.seen, self.last, self.half) = (0.0, 0.0, (0.0, 0.0));
        }
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::PI;

    use kn_math::Complex;
    use kn_units::{Ohms, Seconds, Volts};

    use super::CurrentTransformer;
    use crate::motor_tests::{DT, OMEGA};

    /// 100/1 into 5 Ω with a knee of 100 V: straight to 2 kA.
    fn ct() -> CurrentTransformer {
        CurrentTransformer::new(100.0, Volts::new(100.0), kn_units::RadiansPerSecond::new(OMEGA), Ohms::new(5.0))
    }

    fn mean(v: &[f64]) -> f64 {
        v.iter().sum::<f64>() / f64::from(u32::try_from(v.len()).unwrap())
    }

    /// The same core and burden in time: the RMS secondary current over each cycle, times the ratio, for a primary that starts at `from` of its
    /// wave with the mean it takes, dying over `lasts`.
    fn in_time(amps: f64, from: f64, lasts: f64, cycles: usize) -> Vec<f64> {
        let (knee, steps) = (2.0_f64.sqrt() * 100.0 / OMEGA, 4_000);
        let h = 2.0 * PI / OMEGA / f64::from(steps);
        let root = 2.0_f64.sqrt() * amps / 100.0;
        let (mut flux, mut t) = (0.0_f64, 0.0);
        let mut out = Vec::new();
        for _ in 0..cycles {
            let mut square = 0.0;
            for _ in 0..steps {
                let i = root * ((OMEGA * t + from).cos() - from.cos() * (-t / lasts).exp());
                let next = flux + h * 5.0 * i;
                let gives = next.abs() < knee;
                flux = next.clamp(-knee, knee) * (1.0 - h / super::DRAINS);
                square += if gives { i * i } else { 0.0 } / f64::from(steps);
                t += h;
            }
            out.push(100.0 * square.sqrt());
        }
        out
    }

    /// With no mean: straight to its knee's 2 kA; at 4 kA and 8 kA what the same core gives in time, to 1 %.
    #[test]
    fn past_its_knee_it_gives_the_start_of_each_half_wave() {
        for amps in [100.0, 1_900.0, 4_000.0, 8_000.0] {
            let mut c = ct();
            let omega = kn_units::RadiansPerSecond::new(OMEGA);
            for _ in 0..2_400 {
                c.step(Complex::real(amps), omega, Seconds::new(1e-3), DT);
            }
            let want = in_time(amps, 0.5 * PI, 1e-3, 500)[499];
            println!("{amps} A: {:.0} for {want:.0}", c.seen().value());
            assert!((c.seen().value() / want - 1.0).abs() < 0.01);
        }
    }

    /// With its loop open its relay sees nothing, and 100 A in the line, one in its loop, stand for `√2 · 100 V · √2 / 0.03` = 6.7 kV on its ends; closed again, seven volts and the line's current.
    #[test]
    fn its_open_ends_are_dangerous() {
        let (mut c, omega) = (ct(), kn_units::RadiansPerSecond::new(OMEGA));
        let mut runs = |open: bool| {
            c.open = open;
            (0..240).for_each(|_| c.step(Complex::real(100.0), omega, Seconds::new(1e-3), DT));
            (c.seen().value(), c.across(omega).value())
        };
        let (open, closed) = (runs(true), runs(false));
        println!("{open:?} {closed:?}");
        assert!(open.0 == 0.0 && (open.1 / 6_667.0 - 1.0).abs() < 1e-3);
        assert!((closed.0 / 100.0 - 1.0).abs() < 0.01 && (closed.1 - 7.07).abs() < 0.01);
    }

    /// 1.5 kA, under its knee, out of a circuit of 45 ms and at the worst of the wave: its mean saturates it for a tenth of a second. Turn
    /// by turn its relay reads what the core in time gives over that turn and the last, to an eighth.
    #[test]
    fn a_short_circuits_mean_saturates_it() {
        let (mut c, omega) = (ct(), kn_units::RadiansPerSecond::new(OMEGA));
        let want = in_time(1_500.0, 0.0, 0.045, 12);
        let (mut got, mut peak) = (Vec::new(), 0.0_f64);
        for _ in 0..58 {
            c.step(Complex::real(1_500.0), omega, Seconds::new(0.045), DT);
            peak = peak.max(c.peak().value());
            got.push(c.seen().value());
        }
        // The mean over each turn, 4.8 steps.
        let turns: Vec<f64> =
            got.as_chunks::<24>().0.iter().flat_map(|c| [0, 5, 10, 14, 19].map(|k| mean(&c[k..k + 5]))).collect();
        println!("{turns:.0?}\n{want:.0?}, peak {peak:.0}");
        for (got, want) in turns.iter().skip(1).zip(want.windows(2).map(mean)) {
            assert!((got / want - 1.0).abs() < 0.12, "{got} for {want}");
        }
        assert!(peak > 1.8 * 2.0_f64.sqrt() * 1_500.0);
    }
}
