//! LOD-07 (`lod-networks.md` §8): Kron reduction against the unreduced network, DC and three-phase-style AC.

use kn_math::Complex;
use kn_sparse::{Lu, Scalar};

use crate::KronBlock;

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
    let block = KronBlock::new(n, entries, &candidates).unwrap();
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
