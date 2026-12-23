//! A strip of lorry cloth against what a membrane's own equations say.

use super::*;

const G: DVec3 = DVec3::new(0.0, -9.806_65, 0.0);

/// A strip 2 m by 0.8 m held along its two short ends, blown at by `pressure`, Pa, for 3 s: how far its middle has gone, m, and its pull, N/m.
fn blown(pressure: f64) -> (f64, f64) {
    let (n, m) = (11, 5);
    let point = |i: usize, j: usize| {
        DVec3::new(0.2 * f64::from(u8::try_from(i).unwrap()), 0.0, 0.2 * f64::from(u8::try_from(j).unwrap()))
    };
    let mut s = Sheet::new(&Cloth::LORRY, 0.2, [n, m], point);
    let mut pushes = vec![DVec3::ZERO; n * m];
    for _ in 0..720 {
        pushes.iter_mut().for_each(|p| *p = DVec3::ZERO);
        for c in s.cells() {
            // Face up is what pushes it up; a little drag brings it to rest.
            let up = c.face * c.face.y.signum();
            let push = 0.25 * (pressure * up - 60.0 * up.length() * c.moves);
            c.corners.iter().for_each(|k| pushes[*k] += push);
        }
        s.step(1.0 / 240.0, G, &pushes, |k, at, _, _| {
            if k % n == 0 || k % n == n - 1 {
                *at = point(k % n, k / n);
            }
        });
    }
    (s.at()[2 * n + 5].y, s.pulled())
}

/// A strip across a gap under a steady pressure stands in an arc: `T = p R`, and the arc is as much longer than the gap as the pull stretches it. Solved by hand for its own weight taken off.
#[test]
fn a_strip_bellies_as_a_membrane_does() {
    for pressure in [100.0, 400.0, 1_600.0] {
        let net = pressure - 0.68 * 9.806_65;
        // R from the gap `2 R sin a = L` and the stretch `2 R a = L (1 + p R / k)`.
        let (mut low, mut high) = (1.001, 200.0);
        for _ in 0..60 {
            let r = 0.5 * (low + high);
            let a = f64::asin(1.0 / r);
            if 2.0 * r * a > 2.0 * (1.0 + net * r / 40e3) { low = r } else { high = r }
        }
        let sag = low - (low * low - 1.0).sqrt();
        let (rose, pulls) = blown(pressure);
        println!("{pressure} Pa: rises {rose:.4}, by hand {sag:.4}; pulls {pulls:.0} N/m, by hand {:.0}", net * low);
        assert!((rose / sag - 1.0).abs() < 0.05 && (pulls / (net * low) - 1.0).abs() < 0.12);
    }
}
