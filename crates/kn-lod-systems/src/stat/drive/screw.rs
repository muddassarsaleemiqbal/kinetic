//! A screw in open water or air (`lod-systems.md` §3.1): thrust `T = ρ n² D⁴ K_T(J)` and torque `Q = ρ n² D⁵ K_Q(J)`
//! at the advance ratio `J = v_a / (n D)`, its coefficients kept at even advance ratios and straight between them, which
//! lets the turns a thrust needs be solved for outright (Carlton, *Marine Propellers and Propulsion*, 4th ed., 2018,
//! ch. 6). Behind a hull it meets the wake's slower water, `v_a = v (1 − w)`, and its suction on the hull takes a share
//! of its thrust, `R = T (1 − t)` (ch. 5, 12).

use kn_units::{Meters, RadiansPerSecond};

use super::{Given, Need};
use crate::stat::Archetype;
use crate::stat::ring::{count, index};

/// Halvings in the search for the most turns an engine can keep up.
const HALVINGS: usize = 40;

/// A screw, or several alike on one engine's power.
#[derive(Clone, Debug, PartialEq)]
pub struct Screw {
    /// How many there are.
    pub count: f64,
    /// Each one's diameter.
    pub diameter: Meters,
    /// `K_T` and `K_Q` at advance ratios `step` apart from none.
    coefficients: Vec<(f64, f64)>,
    step: f64,
    /// The wake fraction `w`: 0 in the open.
    pub wake: f64,
    /// The thrust deduction `t`: 0 in the open.
    pub deduction: f64,
    /// The engine's turns to one of the shaft's.
    pub ratio: f64,
}

impl Screw {
    /// One screw of `diameter` in the open, turning with its engine, from its `coefficients` (`K_T`, `K_Q`) at advance
    /// ratios `step` apart from none to where its thrust ends. `None` for fewer than two, or if its thrust does not fall
    /// from the first to none at the last.
    #[must_use]
    pub fn new(diameter: Meters, step: f64, coefficients: &[(f64, f64)]) -> Option<Self> {
        let (first, last) = (coefficients.first()?, coefficients.last()?);
        let sound = coefficients.len() >= 2 && step > 0.0 && diameter.value() > 0.0;
        let falls = first.0 > 0.0 && last.0 < 1e-3 * first.0;
        (sound && falls).then(|| Self {
            count: 1.0,
            diameter,
            coefficients: coefficients.to_vec(),
            step,
            wake: 0.0,
            deduction: 0.0,
            ratio: 1.0,
        })
    }

    /// `K_T` and `K_Q` at advance ratio `advance`, straight on past the last kept.
    #[must_use]
    pub fn coefficients(&self, advance: f64) -> (f64, f64) {
        let k = index(libm::floor(advance.max(0.0) / self.step)).unwrap_or(0);
        let ([thrust, torque], _) = self.lines(k);
        (thrust.0 + thrust.1 * advance, torque.0 + torque.1 * advance)
    }

    /// The lines `K_T` and `K_Q` follow over interval `k` (held at the last), each its value at `J = 0` and its slope,
    /// and the interval.
    fn lines(&self, k: usize) -> ([(f64, f64); 2], usize) {
        let k = k.min(self.coefficients.len() - 2);
        let at = |k: usize| self.coefficients.get(k).copied().unwrap_or((0.0, 0.0));
        let (a, b, from) = (at(k), at(k + 1), self.step * count(k));
        let line = |a: f64, b: f64| {
            let slope = (b - a) / self.step;
            (a - slope * from, slope)
        };
        ([line(a.0, b.0), line(a.1, b.1)], k)
    }

    /// The water's or air's speed at the disc over its diameter for a vehicle at `v`, 1/s: `n J`.
    fn advance(&self, v: f64) -> f64 {
        v.max(0.0) * (1.0 - self.wake) / self.diameter.value()
    }

    /// The turns, 1/s, that push a vehicle at `v` with `force` through `density`: where `K_T(J) (n J)² = c J²`, `c = T /
    /// (ρ D⁴)`, on the interval of `J` that holds it, with `K_T = k₀ + k₁ J` there.
    fn turns(&self, v: f64, density: f64, force: f64) -> f64 {
        let d = self.diameter.value();
        let a = self.advance(v);
        let c = force / (self.count * (1.0 - self.deduction)) / (density * d * d * d * d);
        // The thrust at the kept advance ratios falls as `K_T / J²` does.
        let enough = |k: usize, thrust: f64| {
            let j = self.step * count(k);
            thrust * a * a >= c * j * j
        };
        let k = self.coefficients.iter().enumerate().take_while(|(k, x)| enough(*k, x.0)).count();
        let ([(k0, k1), _], _) = self.lines(k.saturating_sub(1));
        let (slope, root) = (k1 * a, libm::sqrt((k1 * a * k1 * a + 4.0 * c * k0).max(0.0)));
        // The same root twice over, the one whose sum cannot cancel.
        if slope >= 0.0 { 2.0 * c / (slope + root) } else { (root - slope) / (2.0 * k0) }
    }

    /// The push on a vehicle at `v` with the shafts at `n` turns a second, N, and the torque of them all, N·m.
    fn loads(&self, v: f64, density: f64, n: f64) -> (f64, f64) {
        let d = self.diameter.value();
        let (thrust, torque) = self.coefficients(self.advance(v) / n.max(1e-9));
        let scale = self.count * density * n * n * d * d * d * d;
        (scale * thrust * (1.0 - self.deduction), scale * d * torque)
    }

    /// What `kind`'s engine can give through it for a push of `wanted`, `eff` what moves: the shaft turning as fast as
    /// that push needs, or as fast as the engine can keep it, its clutch slipping below the engine's idle.
    pub(super) fn given(&self, kind: &Archetype, (need, eff): (Need, f64), wanted: f64) -> Given {
        let (idle, top) = (kind.engine.idle().value(), kind.engine.top().value());
        let speed = |n: f64| n * core::f64::consts::TAU * self.ratio;
        let resting = Given { gear: 0, ratio: self.ratio, eff, w: idle, most: 0.0 };
        if !need.running || wanted <= 0.0 {
            return resting;
        }
        // Whether the engine keeps the shaft at `n`.
        let keeps = |n: f64| {
            let w = speed(n).max(idle);
            let shaft = self.loads(need.v, need.density, n).1 / (self.ratio * kind.efficiency) + need.alternator / w;
            speed(n) <= top && shaft <= kind.engine.most(RadiansPerSecond::new(w)).value()
        };
        let n = self.turns(need.v, need.density, wanted);
        if keeps(n) {
            return Given { w: speed(n).max(idle), most: wanted, ..resting };
        }
        let (mut low, mut high) = (0.0, n.min(top / speed(1.0)));
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if keeps(middle) { low = middle } else { high = middle }
        }
        let most = self.loads(need.v, need.density, low).0;
        if most <= 0.0 { resting } else { Given { w: speed(low).max(idle), most, ..resting } }
    }

    /// The torque a push of `force` takes from the crank, N·m.
    pub(super) fn crank(&self, kind: &Archetype, need: Need, force: f64) -> f64 {
        let n = self.turns(need.v, need.density, force);
        self.loads(need.v, need.density, n).1.max(0.0) / (self.ratio * kind.efficiency)
    }
}
