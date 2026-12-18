//! STR-07: the streaming count against ASTM E1049-85's example and against an offline count.

use kn_units::Pascals;

use super::{Cycle, DEPTH, Rainflow};
use crate::sn::{Curve, Detail, Mean};

/// Every cycle and half cycle of a history: the stream's closed cycles, then its residue.
fn count(samples: &[f64], gate: f64) -> (Vec<Cycle>, usize) {
    let mut rainflow = Rainflow::new(Pascals::new(gate));
    let mut cycles = Vec::new();
    let mut deepest = 0;
    for &sample in samples {
        rainflow.sample(Pascals::new(sample), |cycle| cycles.push(cycle));
        deepest = deepest.max(rainflow.depth());
    }
    rainflow.residue(|cycle| cycles.push(cycle));
    (cycles, deepest)
}

/// ASTM E1049-85's rainflow example, the sequence −2, 1, −3, 5, −1, 3, −4, 4, −2 (as the design reproduces it;
/// the research's `fatigue.py` checked that ASTM's three-point method gives the same spectrum). Range 3: ½ cycle,
/// 4: 1½, 6: ½, 8: 1, 9: ½, exactly.
#[test]
fn str_07_the_astm_example_counts_exactly() {
    let (cycles, _) = count(&[-2.0, 1.0, -3.0, 5.0, -1.0, 3.0, -4.0, 4.0, -2.0], 0.0);
    let spectrum = |range: f64| -> f64 {
        cycles.iter().filter(|cycle| (cycle.range.value() - range).abs() < 1e-12).map(|cycle| cycle.count).sum()
    };
    for (range, expected) in [(3.0, 0.5), (4.0, 1.5), (6.0, 0.5), (8.0, 1.0), (9.0, 0.5)] {
        assert!((spectrum(range) - expected).abs() < 1e-12, "range {range}: {} cycles", spectrum(range));
    }
    let total: f64 = cycles.iter().map(|cycle| cycle.count).sum();
    assert!((total - 4.0).abs() < 1e-12, "no other range is counted");
    let closed = cycles.iter().find(|cycle| (cycle.count - 1.0).abs() < 1e-12);
    assert!(closed.is_some_and(|cycle| (cycle.mean.value() - 1.0).abs() < 1e-12), "the closed 4 is −1 to 3, about 1");
}

/// The history's turning points, as an offline count would take them.
fn turning_points(samples: &[f64]) -> Vec<f64> {
    let mut points: Vec<f64> = Vec::new();
    for &sample in samples {
        match points.as_slice() {
            [.., previous, last] if (last - previous) * (sample - last) > 0.0 => {
                let end = points.len() - 1;
                points[end] = sample;
            }
            [.., last] if (sample - last).abs() < f64::MIN_POSITIVE => {}
            _ => points.push(sample),
        }
    }
    points
}

/// ASTM E1049-85 §5.4.4's three-point rainflow count over a whole history, summed into a Miner damage.
fn offline(points: &[f64], detail: &Detail) -> f64 {
    let damage = |a: f64, b: f64| detail.damage(Pascals::new((a - b).abs()), Pascals::new(0.5 * (a + b)));
    let mut stack: Vec<f64> = Vec::new();
    let mut total = 0.0;
    for &point in points {
        stack.push(point);
        while let [.., a, b, c] = stack.as_slice() {
            let (earlier, later) = ((a - b).abs(), (b - c).abs());
            if later < earlier {
                break;
            }
            let (a, b) = (*a, *b);
            if stack.len() == 3 {
                total += 0.5 * damage(a, b);
                stack.remove(0);
            } else {
                total += damage(a, b);
                let end = stack.len() - 1;
                stack.drain(end - 2..end);
            }
        }
    }
    total + stack.windows(2).map(|pair| 0.5 * damage(pair[0], pair[1])).sum::<f64>()
}

/// A repeatable uniform number in [0, 1).
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        f64::from(u32::try_from(self.0 >> 32).unwrap_or(0)) / 4_294_967_296.0
    }
}

/// A narrow-band history: a 2 Hz swing sampled at 240 Hz whose amplitude wanders, about a 50 MPa mean, with
/// ±3 MPa of noise; and a wide-band one, every sample uniform in 50 ± 100 MPa.
fn histories() -> [Vec<f64>; 2] {
    let mut random = Lcg(0x5eed);
    let mut amplitude = 60e6;
    let narrow = (0..400_000_u32)
        .map(|sample| {
            amplitude = (amplitude + (random.next() - 0.5) * 4e6).clamp(5e6, 140e6);
            let phase = core::f64::consts::TAU * 2.0 * f64::from(sample) / 240.0;
            50e6 + amplitude * kn_math::det::sin(phase) + (random.next() - 0.5) * 6e6
        })
        .collect();
    let wide = (0..400_000).map(|_| 50e6 + (random.next() - 0.5) * 200e6).collect();
    [narrow, wide]
}

/// STR-07: on 400,000 samples, narrow-band (where the stack fills and sheds half cycles) and wide-band, the stream's
/// damage, gated at a quarter of the cut-off or not at all, matches ASTM's offline count within 1e-4.
#[test]
fn str_07_streaming_matches_the_offline_count() {
    let detail =
        Detail { curve: Curve::steel(Pascals::new(80e6)), mean: Mean::Goodman { ultimate: Pascals::new(470e6) } };
    let gate = 0.25 * detail.curve.cutoff().value();
    for (name, history) in ["narrow", "wide"].into_iter().zip(histories()) {
        let expected = offline(&turning_points(&history), &detail);
        for gate in [0.0, gate] {
            let (cycles, deepest) = count(&history, gate);
            let streamed: f64 = cycles.iter().map(|cycle| cycle.count * detail.damage(cycle.range, cycle.mean)).sum();
            let error = (streamed / expected - 1.0).abs();
            assert!(error < 1e-4, "{name} at gate {gate}: {streamed} against {expected}, {error:e}, deepest {deepest}");
            assert!(deepest <= DEPTH);
            if name == "narrow" {
                assert_eq!(deepest, DEPTH, "the narrow-band stack fills and sheds half cycles");
            }
        }
    }
}
