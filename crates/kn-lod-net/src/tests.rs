//! LOD-07 (`lod-networks.md` §8): Kron reduction against the unreduced network, DC and three-phase-style AC.

mod oil;
mod reduction;
mod ward;

use kn_math::Complex;
use kn_sparse::{Lu, Scalar};

use crate::{KronBlock, MOST_DEGREE};

/// A deterministic sequence for the test networks (a 64-bit linear congruential generator, Knuth's MMIX constants).
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        self.0 >> 33
    }
    fn below(&mut self, n: usize) -> usize {
        usize::try_from(self.next()).unwrap_or(0) % n.max(1)
    }
    fn unit(&mut self) -> f64 {
        f64::from(u32::try_from(self.next() % 1_000_000).unwrap_or(0)) / 1e6
    }
}

/// A network's entries, injections and fed nodes.
type Built<S> = (Vec<(usize, usize, S)>, Vec<S>, Vec<usize>);

/// A network of `n` nodes: a random tree with `loops` extra branches of admittance `branch(rng)`, every node shunted
/// by `shunt`, and `fed` nodes injected with `feed(rng)`. Gives its entries, injections and the fed nodes.
fn network<S: Scalar>(
    n: usize,
    (loops, fed): (usize, usize),
    branch: impl Fn(&mut Lcg) -> S,
    (shunt, feed): (S, impl Fn(&mut Lcg) -> S),
) -> Built<S> {
    let mut rng = Lcg(7);
    let mut entries = Vec::new();
    let join = |a: usize, b: usize, y: S, entries: &mut Vec<(usize, usize, S)>| {
        entries.extend([(a, a, y), (b, b, y), (a, b, -y), (b, a, -y)]);
    };
    for k in 1..n {
        let parent = rng.below(k);
        let y = branch(&mut rng);
        join(parent, k, y, &mut entries);
    }
    for _ in 0..loops {
        let (a, b) = (rng.below(n), rng.below(n));
        let y = branch(&mut rng);
        if a != b {
            join(a, b, y, &mut entries);
        }
    }
    entries.extend((0..n).map(|k| (k, k, shunt)));
    let mut injections = vec![S::ZERO; n];
    let mut fed_nodes = Vec::new();
    while fed_nodes.len() < fed {
        let k = rng.below(n);
        if !fed_nodes.contains(&k) {
            fed_nodes.push(k);
            if let Some(i) = injections.get_mut(k) {
                *i = feed(&mut rng);
            }
        }
    }
    (entries, injections, fed_nodes)
}

/// Solves the `n`-unknown system `entries` x = `b`.
fn solve<S: Scalar>(n: usize, entries: &[(usize, usize, S)], b: &[S]) -> Vec<S> {
    let pairs: Vec<(usize, usize)> = entries.iter().map(|&(r, c, _)| (r, c)).chain((0..n).map(|k| (k, k))).collect();
    let mut lu = Lu::symbolic(n, &pairs);
    for &(r, c, v) in entries {
        lu.add(r, c, v);
    }
    lu.factor().unwrap();
    let mut x = b.to_vec();
    lu.solve(&mut x);
    x
}

/// `xᵀ Y x` (the power the network takes, with `x` its potentials), summed term by term.
fn power<S: Scalar>(entries: &[(usize, usize, S)], x: &[S]) -> S {
    let mut p = S::ZERO;
    for &(r, c, v) in entries {
        p += x[r] * v * x[c];
    }
    p
}

/// Reduces, solves the boundary, restores, and gives the worst relative error of every node's value against the
/// unreduced solution, the power's relative error, and the share of nodes eliminated.
fn check<S: Scalar>(n: usize, entries: &[(usize, usize, S)], injections: &[S], fed: &[usize]) -> (f64, f64, f64) {
    let full = solve(n, entries, injections);
    let candidates: Vec<usize> = (0..n).filter(|k| !fed.contains(k)).collect();
    let block = KronBlock::new(n, entries, &candidates, MOST_DEGREE).unwrap();
    let m = block.boundary().len();
    let reduced = solve(m, block.reduced(), &block.injection(injections));
    let restored = block.restore(&reduced, injections);
    let scale = full.iter().map(|v| v.magnitude()).fold(0.0, f64::max);
    let worst = full.iter().zip(&restored).map(|(a, b)| (*a - *b).magnitude()).fold(0.0, f64::max) / scale;
    let (p_full, p_reduced) = (power(entries, &full), power(block.reduced(), &reduced));
    let p_error = (p_full - p_reduced).magnitude() / p_full.magnitude();
    let share = f64::from(u32::try_from(block.interior().len()).unwrap()) / f64::from(u32::try_from(n).unwrap());
    (worst, p_error, share)
}

#[test]
fn a_dc_harness_reduces_exactly() {
    // A 200-node harness: cables of 1 to 100 S, twenty loops, a 1e-9 S shunt at every node, twenty loads and
    // sources of up to ±10 A; every other node is a candidate.
    let (entries, injections, fed) =
        network(200, (20, 20), |r: &mut Lcg| 1.0 + 99.0 * r.unit(), (1e-9, |r: &mut Lcg| 20.0 * r.unit() - 10.0));
    // Node 0 is the battery's ground strap to the chassis: 1 S to the reference.
    let entries: Vec<_> = entries.into_iter().chain([(0, 0, 1.0)]).collect();
    let (worst, power, share) = check(200, &entries, &injections, &fed);
    assert!(worst <= 1e-10, "every node within 1e-10 of the unreduced network: {worst:e}");
    assert!(power <= 1e-10, "the I²R loss within 1e-10: {power:e}");
    assert!(share >= 0.8, "most of the passive nodes eliminated: {share}");
}

#[test]
fn an_ac_feeder_reduces_exactly() {
    // A 100-bus feeder: lines of R 0.01 to 0.5 Ω and X 0.01 to 0.8 Ω, ten loops, each bus's line charging j1e-4 S
    // and a little leakage, fifteen buses drawing or feeding unbalanced currents.
    let (entries, injections, fed) = network(
        100,
        (10, 15),
        |r: &mut Lcg| {
            let z = Complex::new(0.01 + 0.49 * r.unit(), 0.01 + 0.79 * r.unit());
            Complex::ONE / z
        },
        (Complex::new(1e-6, 1e-4), |r: &mut Lcg| Complex::new(200.0 * r.unit() - 100.0, 200.0 * r.unit() - 100.0)),
    );
    let entries: Vec<_> = entries.into_iter().chain([(0, 0, Complex::new(50.0, -20.0))]).collect();
    let (worst, power, share) = check(100, &entries, &injections, &fed);
    assert!(worst <= 1e-10, "every bus within 1e-10 of the unreduced feeder: {worst:e}");
    assert!(power <= 1e-10, "the complex power within 1e-10: {power:e}");
    assert!(share >= 0.7, "most of the passive buses eliminated: {share}");
}

/// Two oil tanks joined by an orifice, shut until it opens: the network, the orifice and the tanks.
type Tanks = (
    kn_net_core::Network<f64>,
    kn_net_core::Handle<kn_net_fluid::Orifice>,
    [kn_net_core::Handle<kn_net_fluid::Tank>; 2],
);

fn tanks() -> Tanks {
    use kn_net_core::{Domain, Network, Settings};
    use kn_net_fluid::{HYDRAULIC_OIL, Orifice, Tank};
    use kn_units::{CubicMeters, SquareMeters};
    let mut net = Network::new(Settings::default());
    let (a, b) = (net.node(Domain::Hydraulic), net.node(Domain::Hydraulic));
    let tank =
        |at, held| Tank::new(at, SquareMeters::new(0.25), CubicMeters::new(0.1), CubicMeters::new(held), HYDRAULIC_OIL);
    let first = net.add(tank(a, 0.08));
    let second = net.add(tank(b, 0.01));
    let orifice = net.add(Orifice::new(a, b, SquareMeters::new(0.0), HYDRAULIC_OIL));
    (net, orifice, [first, second])
}

#[test]
fn a_network_at_a_coarser_cadence_keeps_its_time_and_its_oil() {
    // LOD-11's catch-up: one network at 240 Hz, its twin at 60 Hz (phase 3) until the orifice opens at tick 101,
    // mid-frame, when the twin is promoted and catches up at once. Every step covers exactly the ticks since the last,
    // and the oil held stays what it was.
    use kn_units::{Seconds, SquareMeters};
    let h = 1.0 / 240.0;
    let ((mut fast, fast_orifice, fast_tanks), (mut slow, slow_orifice, slow_tanks)) = (tanks(), tanks());
    let held = |net: &kn_net_core::Network<f64>, t: &[kn_net_core::Handle<kn_net_fluid::Tank>; 2]| {
        t.iter().map(|&k| net.get(k).map_or(0.0, |x| x.contents().value())).sum::<f64>()
    };
    let start = held(&slow, &slow_tanks);
    let mut cadence = crate::Cadence::new(4, 3, 0);
    let mut covered = 0;
    for tick in 1..=480u64 {
        if tick == 101 {
            for (net, o) in [(&mut fast, fast_orifice), (&mut slow, slow_orifice)] {
                if let Some(x) = net.get_mut(o) {
                    x.set_area(SquareMeters::new(20e-6));
                }
            }
            if let Some(ticks) = cadence.set_divisor(1, 3, tick - 1) {
                slow.step(Seconds::new(h * f64::from(u32::try_from(ticks).unwrap()))).unwrap();
                covered += ticks;
                cadence.stepped(tick - 1);
            }
        }
        fast.step(Seconds::new(h)).unwrap();
        if let Some(ticks) = cadence.due(tick) {
            slow.step(Seconds::new(h * f64::from(u32::try_from(ticks).unwrap()))).unwrap();
            covered += ticks;
            cadence.stepped(tick);
        }
        assert!((held(&slow, &slow_tanks) - start).abs() <= 1e-10, "oil kept at tick {tick}");
    }
    assert_eq!((covered, cadence.last()), (480, 480), "every tick covered once");
    // Both passed oil from the same tick (about 14 cc by the end): the twin's within 1 % of the 240 Hz network's.
    let first = |net: &kn_net_core::Network<f64>, t: &[kn_net_core::Handle<kn_net_fluid::Tank>; 2]| {
        net.get(t[0]).map_or(0.0, |x| x.contents().value())
    };
    let moved = 0.08 - first(&fast, &fast_tanks);
    assert!(moved > 1e-5, "oil passed: {moved}");
    assert!((first(&fast, &fast_tanks) - first(&slow, &slow_tanks)).abs() <= 0.01 * moved);
}

#[test]
fn a_network_put_away_goes_on_from_what_it_held() {
    // LOD3's networks: put away with oil running, taken out into one built the same way, and stepped on beside the
    // original. Bringing back what it held brings the same flow; nothing of the solver was kept, so to its tolerance.
    use kn_units::{Seconds, SquareMeters};
    let h = Seconds::new(1.0 / 240.0);
    let ((mut a, orifice, held), (mut b, _, _)) = (tanks(), tanks());
    if let Some(x) = a.get_mut(orifice) {
        x.set_area(SquareMeters::new(20e-6));
    }
    for _ in 0..240 {
        a.step(h).unwrap();
    }
    b.take_out(&a.put_away().unwrap()).unwrap();
    let oil = |net: &kn_net_core::Network<f64>| net.get(held[0]).map_or(0.0, |x| x.contents().value());
    assert_eq!(oil(&a).to_bits(), oil(&b).to_bits());
    let start = oil(&a);
    for _ in 0..240 {
        a.step(h).unwrap();
        b.step(h).unwrap();
    }
    let moved = start - oil(&a);
    assert!(moved > 1e-6 && (oil(&a) - oil(&b)).abs() < 1e-6 * moved, "{moved} m3 moved, {} apart", oil(&a) - oil(&b));
    // One of another size takes nothing.
    let mut other = kn_net_core::Network::<f64>::default();
    assert!(other.take_out(&a.put_away().unwrap()).is_err());
}
