//! A transformer's magnetising branch, with a core that saturates: what it draws at rest, and its **inrush** when it is switched on
//! (`PLAN.md` §17.6a; `docs/catalogue/power-electronics.md`, `transformer`).
//!
//! **Flux is continuous.** A winding on `v = √2 V cos(ωt + φ)` carries the flux `√2 V/ω · sin(ωt + φ)` and whatever constant it takes to
//! start from the flux its core had. So at any change of its voltage the constant takes up the difference at that moment of the wave:
//! switched on at a voltage's zero its flux runs to twice its rated peak, on its core's remanence to more; switched on at a peak, to no more
//! than at rest. Switched off, what flux it had stays, up to its core's remanence.
//!
//! **The core** is two straight lines (Greenwood, *Electrical Transients in Power Systems*, 2nd ed., 1991, ch. 5; Blume et al., *Transformer
//! Engineering*, 2nd ed., 1951, ch. 2): hardly any current up to its knee, and its winding's air-core inductance past it. Over the knee the
//! current is a clipped cosine once a cycle, half its conduction angle `α` with `cos α = (knee − offset)/amplitude`, whose mean and harmonics
//! are integrals:
//!
//! ```text
//! I₀ = (m sin α − s α)/(π x)      I₁ = m (α − sin α cos α)/(π x)
//! Iₙ = 2 m (sin nα cos α − n cos nα sin α)/(π x n (n² − 1))
//! ```
//!
//! for an amplitude `m`, headroom `s` and air-core reactance `x`, all per unit. `I₁` goes into the phasor network; the others are read beside
//! it, the second being what a relay tells an inrush from a fault by. **It dies away** by the mean: `I₀` through the resistance of its winding
//! and what feeds it takes flux off the constant, quickly while the pulses are high, then ever slower.
//!
//! Left out: the harmonics' own drop in what feeds it, so a weak supply's peaks come out somewhat high, and the inrush a neighbour on the
//! same bus is drawn into by that drop's mean (sympathetic inrush).

use core::f64::consts::PI;

use kn_math::Complex;
use kn_units::{Amps, Seconds, VoltAmperes, Volts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// A core and its winding, per unit of the winding's rated voltage and current.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Core {
    /// Its magnetising current under the knee, and its iron's loss.
    pub no_load: (f64, f64),
    /// Its knee, a multiple of its rated peak flux.
    pub knee: f64,
    /// Its energised winding's air-core reactance.
    pub air: f64,
    /// The most flux it keeps with no current, a multiple of its rated peak flux.
    pub remanence: f64,
    /// The resistance of its winding and of what feeds it.
    pub resistance: f64,
}

impl Core {
    /// A distribution transformer of some hundreds of kVA: 1 % and 0.15 % at no load, a knee at 1.2 and a remanence of 0.7 (estimates of the
    /// class), and as much air-core reactance and resistance as give the inrush that its makers state: a first peak of 10
    /// to 12 times its rated current, half that 0.2 to 0.35 s later (Schneider Electric, *MV design guide*, transformer protection, 250 to
    /// 1,000 kVA).
    pub const DISTRIBUTION: Self =
        Self { no_load: (0.01, 0.001_5), knee: 1.2, air: 0.16, remanence: 0.7, resistance: 0.004 };
}

/// The voltage, per unit, under which a winding counts as switched off.
const DEAD: f64 = 0.02;

/// One winding's flux and what it draws.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Limb {
    /// Its flux's constant part and its amplitude, per unit of its rated peak.
    offset: f64,
    amplitude: f64,
    voltage: Complex,
    /// Its admittance for the coming step, per unit, and its current at the last commit, A.
    admittance: Complex,
    current: Complex,
}

/// A three-phase transformer's magnetising branch on one of its sides. Terminals: a, b, c and the star point its windings end on; windings in
/// delta use the first three.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Magnetising {
    terminals: [Node; 4],
    delta: bool,
    core: Core,
    /// The winding's rated voltage and current (RMS), and the frequency they are for, rad/s.
    rated: (f64, f64, f64),
    /// The network's angle since it began, rad.
    clock: f64,
    limbs: [Limb; 3],
}

/// The pulse one side of a core draws: `α`, or none.
fn conducts(headroom: f64, amplitude: f64) -> Option<f64> {
    (amplitude > headroom && amplitude > 0.0).then(|| kn_math::det::acos(kn_math::det::max(headroom / amplitude, -1.0)))
}

/// The amplitude of the `n`th harmonic of the pulse `max(m cos ψ − s, 0)/x`; its mean for 0.
fn pulse(headroom: f64, amplitude: f64, air: f64, n: u32) -> f64 {
    let Some(alpha) = conducts(headroom, amplitude) else { return 0.0 };
    let (sin, cos) = kn_math::det::sin_cos(alpha);
    let over = PI * air;
    // Past a full turn's conduction the pulse is the whole cosine: the headroom is then what it hangs from.
    match n {
        0 => (amplitude * sin - headroom * alpha) / over,
        1 => amplitude * (alpha - sin * cos) / over,
        _ => {
            let k = f64::from(n);
            let (sn, cn) = kn_math::det::sin_cos(k * alpha);
            2.0 * amplitude * (sn * cos - k * cn * sin) / (over * k * (k * k - 1.0))
        }
    }
}

impl Magnetising {
    /// The branch across a transformer's windings in delta between `a`, `b` and `c`, at `line` volts, of `rating`, at `omega`.
    #[must_use]
    pub fn delta([a, b, c]: [Node; 3], rating: VoltAmperes, line: Volts, omega: f64, core: Core) -> Self {
        let voltage = line.value();
        Self::of([a, b, c, Node::REFERENCE], true, (voltage, rating.value() / (3.0 * voltage), omega), core)
    }

    /// The branch across windings in star on the fourth terminal.
    #[must_use]
    pub fn star(terminals: [Node; 4], rating: VoltAmperes, line: Volts, omega: f64, core: Core) -> Self {
        let voltage = line.value() / libm::sqrt(3.0);
        Self::of(terminals, false, (voltage, rating.value() / (3.0 * voltage), omega), core)
    }

    fn of(terminals: [Node; 4], delta: bool, rated: (f64, f64, f64), core: Core) -> Self {
        Self { terminals, delta, core, rated, clock: 0.0, limbs: [Limb::default(); 3] }
    }

    /// Leaves its cores magnetised with `flux` in each, multiples of their rated peak; no more than they can keep stays.
    pub fn magnetise(&mut self, flux: [f64; 3]) {
        let most = self.core.remanence;
        for (l, f) in self.limbs.iter_mut().zip(flux) {
            l.offset = kn_math::det::clamp(f, -most, most);
        }
    }

    const fn ends(&self, k: usize) -> (usize, usize) {
        if self.delta { (k, (k + 1) % 3) } else { (k, 3) }
    }

    /// The `n`th harmonic's amplitude in a limb, per unit of rated peak current, along its flux's own.
    fn harmonic_of(&self, l: &Limb, n: u32) -> f64 {
        let Core { knee, air, .. } = self.core;
        let up = pulse(knee - l.offset, l.amplitude, air, n);
        let down = pulse(knee + l.offset, l.amplitude, air, n);
        // The other half's pulse is this one's half a turn on and upside down.
        if n % 2 == 1 { up + down } else { up - down }
    }

    /// The flux's constant part and its amplitude in each core, multiples of its rated peak.
    #[must_use]
    pub fn flux(&self) -> [(f64, f64); 3] {
        self.limbs.map(|l| (l.offset, l.amplitude))
    }

    /// The fundamental current in each winding (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.limbs.map(|l| Amps::new(l.current.abs()))
    }

    /// The fundamental current into each of a, b and c (phasor, RMS).
    #[must_use]
    pub fn fundamental(&self) -> [Complex; 3] {
        self.lines(self.limbs.map(|l| l.current))
    }

    /// The `n`th harmonic's current into each of a, b and c (phasor, RMS, at `n` times the frequency), 2 and up.
    #[must_use]
    pub fn harmonic(&self, n: u32) -> [Complex; 3] {
        let wound = self.limbs.map(|l| {
            let size = self.harmonic_of(&l, n) * self.rated.1;
            Complex::polar(size, f64::from(n) * (l.voltage.arg() - 0.5 * PI))
        });
        self.lines(wound)
    }

    /// Terminal currents of the windings'.
    fn lines(&self, wound: [Complex; 3]) -> [Complex; 3] {
        let [a, b, c] = wound;
        if self.delta { [a - c, b - a, c - b] } else { wound }
    }

    /// The current into a, b and c at the network's angle `turn` past now, A: the wave itself, its mean and all its harmonics.
    #[must_use]
    pub fn wave(&self, turn: f64) -> [Amps; 3] {
        let root = libm::sqrt(2.0);
        let wound = self.limbs.map(|l| {
            let psi = self.clock + turn + l.voltage.arg() - 0.5 * PI;
            let flux = l.offset + l.amplitude * kn_math::det::cos(psi);
            let past = kn_math::det::max(flux.abs() - self.core.knee, 0.0);
            let linear = self.core.no_load.0 * l.amplitude * kn_math::det::cos(psi);
            Complex::real(root * self.rated.1 * (flux.signum() * past / self.core.air + linear))
        });
        self.lines(wound).map(|i| Amps::new(i.re))
    }

    /// The most the wave reaches over a turn in a, b and c, and its RMS value.
    #[must_use]
    pub fn felt(&self) -> [(Amps, Amps); 3] {
        const POINTS: u32 = 48;
        let mut out = [(0.0, 0.0); 3];
        for k in 0..POINTS {
            let i = self.wave(2.0 * PI * f64::from(k) / f64::from(POINTS));
            for ((most, square), i) in out.iter_mut().zip(i) {
                *most = kn_math::det::max(*most, i.value().abs());
                *square += i.value() * i.value() / f64::from(POINTS);
            }
        }
        out.map(|(most, square)| (Amps::new(most), Amps::new(libm::sqrt(square))))
    }

    /// A limb's admittance at `amplitude` of flux, per unit.
    fn admits(&self, l: &Limb, omega: f64) -> Complex {
        let (magnetising, iron) = self.core.no_load;
        let slow = self.rated.2 / kn_math::det::max(omega, 1e-3);
        let past = if l.amplitude > DEAD { self.harmonic_of(l, 1) / l.amplitude } else { 0.0 };
        Complex::new(iron, -(magnetising + past) * slow)
    }

    /// Takes a limb's new voltage up: its flux goes on from where it was.
    fn turn(&self, l: &mut Limb, voltage: Complex, omega: f64, dt: Seconds) {
        let amplitude = voltage.abs() / self.rated.0 * self.rated.2 / kn_math::det::max(omega, 1e-3);
        let flux = |amplitude: f64, v: Complex| amplitude * kn_math::det::sin(self.clock + v.arg());
        l.offset += flux(l.amplitude, l.voltage) - flux(amplitude, voltage);
        (l.amplitude, l.voltage) = (amplitude, voltage);
        let Core { no_load, remanence, resistance, .. } = self.core;
        if amplitude < DEAD {
            l.offset = kn_math::det::clamp(l.offset, -remanence, remanence);
            return;
        }
        // Backward in time on the mean's own slope, so a deep pulse does not carry it past its rest.
        let mean = |offset: f64| self.harmonic_of(&Limb { offset, ..*l }, 0) + no_load.0 * offset;
        let now = mean(l.offset);
        let slope = (mean(l.offset + 1e-4) - now) / 1e-4;
        let rate = self.rated.2 * resistance * dt.value();
        l.offset -= rate * now / (1.0 + rate * kn_math::det::max(slope, 0.0));
    }
}

impl Element<Complex> for Magnetising {
    fn terminals(&self) -> &[Node] {
        self.terminals.get(..if self.delta { 3 } else { 4 }).unwrap_or(&[])
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let base = self.rated.1 / self.rated.0;
        for (k, l) in self.limbs.iter().enumerate() {
            let (p, q) = self.ends(k);
            let y = l.admittance.scale(base);
            between(flows, jac, self.terminals().len(), (p, q), (at(v, p) - at(v, q)) * y, y);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let (omega, base) = (ctx.omega.value(), self.rated.1 / self.rated.0);
        let mut limbs = self.limbs;
        for (k, l) in limbs.iter_mut().enumerate() {
            let (p, q) = self.ends(k);
            let voltage = at(v, p) - at(v, q);
            l.current = voltage * l.admittance.scale(base);
            self.turn(l, voltage, omega, ctx.dt);
            l.admittance = self.admits(l, omega);
        }
        self.limbs = limbs;
        self.clock = libm::fmod(self.clock + omega * ctx.dt.value(), 2.0 * PI);
    }
}

#[cfg(test)]
mod tests;
