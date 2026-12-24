//! A drive's front end on the supply (`machines-electric.md` §3.2): a six-pulse diode rectifier drawing what its DC
//! link takes.
//!
//! A diode bridge draws its fundamental current a little behind the voltage, by its commutation (Mohan, Undeland &
//! Robbins, *Power Electronics*, 3rd ed., §5.6: a displacement factor near 1, taken 0.95 here as the design has it),
//! whatever the motor's own power factor, and power never flows back through it. So on phasors it is a balanced
//! three-wire load of a given power at that factor, `I₁ = P / (√3 V_LL cos φ₁)`: as the supply sags it draws more, as
//! a constant power does. Its admittance is set each step from the last step's voltage, `y = P (1 − j tan φ₁) / Σ|u|²`,
//! which settles in a few steps wherever the supply can carry the load, and it is a plain impedance below half its
//! rated voltage, where no constant power could be had.
//!
//! The current's harmonics are not in the network; [`Rectifier::distortion`] says what they are beside the
//! fundamental, and [`Rectifier::line_current`] the current a cable or a fuse feels with them.

use kn_math::Complex;
use kn_units::{Amps, Volts, Watts};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};

/// The displacement factor, `cos φ₁`.
const DISPLACEMENT: f64 = 0.95;
/// The current's total harmonic distortion with a choke on the link or the line: a bridge's square wave of 120° has
/// `√(π²/9 − 1)` = 0.311 (Mohan et al. §5.6).
const CHOKED: f64 = 0.311;
/// How far from its power a held one may draw, as a share of it.
const HOLDS: f64 = 1e-3;
/// The voltage, per unit of rated, under which it is an impedance.
const FLOOR: f64 = 0.5;

/// A six-pulse rectifier's supply side. Terminals: a, b, c.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Rectifier {
    terminals: [Node; 3],
    /// Its rated voltage a phase.
    rated: f64,
    distortion: f64,
    power: f64,
    /// The mean square phase voltage at the last commit, V².
    square: f64,
    /// The one its impedance is made for, and whether it keeps to that until its power is set again.
    against: f64,
    held: bool,
    currents: [Complex; 3],
    drawn: Complex,
}

/// The phase voltages from the terminals' own star point.
fn phases(v: &[Complex]) -> [Complex; 3] {
    let mid = (at(v, 0) + at(v, 1) + at(v, 2)).scale(1.0 / 3.0);
    core::array::from_fn(|k| at(v, k) - mid)
}

impl Rectifier {
    /// A rectifier on a supply of `line` volts line to line, choked, drawing nothing yet.
    #[must_use]
    pub fn new(terminals: [Node; 3], line: Volts) -> Self {
        let rated = line.value() / 1.732_050_807_568_877_2;
        Self {
            terminals,
            rated,
            distortion: CHOKED,
            power: 0.0,
            square: rated * rated,
            against: rated * rated,
            held: false,
            currents: [Complex::ZERO; 3],
            drawn: Complex::ZERO,
        }
    }

    /// The same with its current's total harmonic distortion stated (a small drive with no choke: near 1).
    #[must_use]
    pub fn with_distortion(self, distortion: f64) -> Self {
        Self { distortion: kn_math::det::max(distortion, 0.0), ..self }
    }

    /// Sets the power its link took from it over the last step, to draw over the next. A diode bridge gives none back.
    pub fn set_power(&mut self, power: Watts) {
        self.power = kn_math::det::max(power.value(), 0.0);
        self.against = self.square;
    }

    /// Has it keep, or no longer keep, the impedance that draws its power at the voltage it had when that was last set,
    /// while its voltage is within [`HOLDS`] of that one's square. One stepped seldom, far from anybody, then changes
    /// nothing in its network between its own steps while the supply is quiet.
    pub const fn hold(&mut self, held: bool) {
        self.held = held;
    }

    fn admittance(&self) -> Complex {
        let tan = kn_math::det::sqrt(1.0 - DISPLACEMENT * DISPLACEMENT) / DISPLACEMENT;
        Complex::new(1.0, -tan).scale(self.conductance())
    }

    /// Its conductance a phase, S: all its stamp reads of its state.
    fn conductance(&self) -> f64 {
        let floor = FLOOR * self.rated;
        self.power / (3.0 * kn_math::det::max(self.against, floor * floor))
    }

    /// The line-to-line voltage it stands on: what its link's feed is made of.
    #[must_use]
    pub fn line_voltage(&self) -> Volts {
        Volts::new(kn_math::det::sqrt(3.0 * self.square))
    }

    /// The complex power it draws at the last commit.
    #[must_use]
    pub fn input(&self) -> Complex {
        self.drawn
    }

    /// The fundamental current in each line (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// Its current's total harmonic distortion, over the fundamental.
    #[must_use]
    pub const fn distortion(&self) -> f64 {
        self.distortion
    }

    /// The `n`th harmonic it draws in each line (phasor, RMS, at `n` times the frequency): a six-pulse bridge's square blocks have `1/n` of the
    /// fundamental at 5, 7, 11, 13 and on, and none else (Mohan et al. §5.6). A drive with no choke draws more, in proportion to its distortion.
    #[must_use]
    pub fn harmonic(&self, n: u32) -> [Complex; 3] {
        if n < 2 || (n % 6 != 1 && n % 6 != 5) {
            return [Complex::ZERO; 3];
        }
        let times = f64::from(n);
        let share = self.distortion / CHOKED / times;
        // A block's 5th, 11th and so on stand on their heads over its middle.
        let sign = if n % 6 == 5 { -share } else { share };
        self.currents.map(|i| Complex::polar(sign * i.abs(), times * i.arg()))
    }

    /// The largest line current with its harmonics (RMS): what heats the cable.
    #[must_use]
    pub fn line_current(&self) -> Amps {
        let most = self.currents.iter().fold(0.0, |a, i| kn_math::det::max(a, i.abs()));
        Amps::new(most * kn_math::det::sqrt(1.0 + self.distortion * self.distortion))
    }
}

impl Element<Complex> for Rectifier {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let y = self.admittance();
        for (j, u) in phases(v).into_iter().enumerate() {
            add(flows, j, y * u);
            for k in 0..3 {
                let share = if j == k { 2.0 / 3.0 } else { -1.0 / 3.0 };
                add(jac, j * 3 + k, y.scale(share));
            }
        }
    }

    fn stamp_key(&self) -> Option<u64> {
        Some(self.conductance().to_bits())
    }

    fn commit(&mut self, _: &Ctx, v: &[Complex]) {
        let (y, u) = (self.admittance(), phases(v));
        self.currents = u.map(|u| y * u);
        self.drawn = u.iter().zip(&self.currents).fold(Complex::ZERO, |s, (&u, &i)| s + u * i.conj());
        self.square = u.iter().map(|u| u.norm_sqr()).sum::<f64>() / 3.0;
        if !self.held || (self.square - self.against).abs() > HOLDS * self.against {
            self.against = self.square;
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_math::Complex;
    use kn_units::{Henries, Ohms, RadiansPerSecond, Volts, Watts};

    use super::Rectifier;
    use crate::Source;
    use crate::motor_tests::{DT, OMEGA, PHASE, close};
    use kn_net_core::{Domain, Network, Node};

    /// Its fundamental and its harmonics to the 49th make a block of 120°, flat to within their ripple and nothing for the last third.
    #[test]
    fn its_harmonics_make_a_block() {
        let mut r = Rectifier::new([Node::REFERENCE; 3], Volts::new(400.0));
        r.currents[0] = Complex::polar(1.0, 0.3);
        let wave = |turn: f64| {
            let (base, all) = (0.3 + turn, 2..50_u32);
            all.map(|n| (r.harmonic(n)[0], f64::from(n)))
                .fold(base.cos(), |s, (i, n)| s + i.abs() * (n * turn + i.arg()).cos())
        };
        // The block's height over its fundamental's peak: π/(2√3).
        let height = core::f64::consts::PI / (2.0 * 3.0_f64.sqrt());
        assert!((wave(-0.3) / height - 1.0).abs() < 0.06, "{}", wave(-0.3));
        assert!(
            (wave(-0.3 + 0.8) / height - 1.0).abs() < 0.06 && wave(-0.3 + core::f64::consts::FRAC_PI_2).abs() < 0.06
        );
    }

    /// A 30 kW drive on a weak supply (400 V behind 0.4 Ω of reactance a phase): the settled voltage is the two-bus
    /// constant-power solution `V⁴ + (2 Q X − E²) V² + X² |S|² = 0` (0.01 %), the source gives the 30 kW at 0.95 at the
    /// bridge, its fundamental is `P / (√3 V_LL cos φ₁)` and its RMS current 4.7 % more. Asked to give power back, it
    /// draws nothing.
    #[test]
    fn a_drives_front_end_draws_its_power_whatever_the_supply() {
        let mut net = Network::<Complex>::default();
        let [a, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        let supply = [a, b, c, Node::REFERENCE];
        let x = 0.4;
        net.add(Source::balanced(supply, Volts::new(PHASE), 0.0, Ohms::new(1e-9), Henries::new(x / OMEGA)));
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let r = net.add(Rectifier::new([a, b, c], Volts::new(400.0)));
        net.get_mut(r).unwrap().set_power(Watts::new(30e3));
        for _ in 0..24 {
            net.step(DT).unwrap();
        }
        let (p, q) = (10e3, 10e3 * (1.0_f64 - 0.95 * 0.95).sqrt() / 0.95);
        let half = 0.5 * PHASE * PHASE - q * x;
        let v = (half + (half * half - x * x * (p * p + q * q)).sqrt()).sqrt();
        let front = net.get(r).unwrap();
        let line = front.line_voltage().value();
        assert!(close(line, 3.0_f64.sqrt() * v, 1e-4), "{line} V, want {}", 3.0_f64.sqrt() * v);
        assert!(close(front.input().re, 30e3, 1e-4) && close(front.input().re / front.input().abs(), 0.95, 1e-9));
        let i = front.currents()[0].value();
        assert!(close(i, p / (v * 0.95), 1e-4), "{i} A");
        assert!(close(front.line_current().value() / i, 1.047, 1e-3));
        net.get_mut(r).unwrap().set_power(Watts::new(-5e3));
        net.step(DT).unwrap();
        assert!(net.get(r).unwrap().input().abs() < 1e-9);
    }

    /// Held, it is one impedance while its voltage stays by the one its power was set at: set to 11 kW at 400 V, then at
    /// 0.02 % less it draws 0.04 % less than that, and at 360 V its 11 kW again.
    #[test]
    fn held_it_draws_by_the_voltage_squared_until_that_is_a_thousandth_off() {
        let mut net = Network::<Complex>::default();
        let [a, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        let supply = [a, b, c, Node::REFERENCE];
        let source = net.add(Source::balanced(supply, Volts::new(PHASE), 0.0, Ohms::new(1e-6), Henries::new(0.0)));
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let r = net.add(Rectifier::new([a, b, c], Volts::new(400.0)));
        let mut drawn = |lines: f64, sets: bool| {
            net.get_mut(source).unwrap().set_balanced(Volts::new(lines * PHASE), 0.0);
            net.step(DT).unwrap();
            if sets {
                let r = net.get_mut(r).unwrap();
                r.hold(true);
                r.set_power(Watts::new(11e3));
            }
            net.step(DT).unwrap();
            net.get(r).unwrap().input().re
        };
        assert!(close(drawn(1.0, true), 11e3, 1e-6));
        assert!(close(drawn(0.9998, false), 0.9998 * 0.9998 * 11e3, 1e-6));
        assert!(close(drawn(0.9, false), 11e3, 1e-6));
    }
}
