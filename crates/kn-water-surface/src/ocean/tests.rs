//! HYDW-02's FFT ocean: Parseval's identity on the realised surface, the bands' share of the spectrum's variance,
//! the waves' travel by the dispersion relation, and the depth-limited height.

use kn_math::Complex;
use kn_units::{Meters, Seconds};

use super::Ocean;
use crate::spectrum::tests::hydw_02_sea;

/// The realised surface's mean square equals `Σ |h(k, t)|²` (Parseval) within 1e-6 at two times for each band, and
/// its mean is zero; together the bands hold the spectrum's `m₀` = 0.586 85 m² within 3 % (the swell patch resolves
/// the 79 m peak waves with only three bins a wavelength, so its sum runs about 2.4 % high).
#[test]
fn hydw_02_parseval_and_the_bands_share_of_m0() {
    let ocean = Ocean::new(42, &hydw_02_sea(), None);
    for t in [0.0, 37.25] {
        for band in &ocean.bands {
            let surface = band.surface(Seconds::new(t));
            let n = f64::from(u32::try_from(surface.len()).unwrap_or(1));
            let square = surface.iter().map(|x| x * x).sum::<f64>() / n;
            let spectral: f64 = band.spectrum(Seconds::new(t)).iter().map(|c| c.norm_sqr()).sum();
            assert!(((square - spectral) / spectral).abs() < 1e-6, "{square} against {spectral}");
            assert!((surface.iter().sum::<f64>() / n).abs() < 1e-9);
        }
    }
    let m0: f64 = ocean.bands.iter().map(super::Band::expected_variance).sum();
    assert!(((m0 - 0.586_85) / 0.586_85).abs() < 0.03, "{m0}");
}

/// Each bin moves by its own dispersion: the realised surface at `t` equals the direct sum
/// `Σ Re(h(k, t) e^(i k·x))` at sampled cells within 1e-9 m, so each wave's crest travels at `ω(k) / k`; the same seed
/// gives the same sea, another seed another.
#[test]
fn hydw_02_the_surface_is_its_spectrum_advanced_in_time() {
    let ocean = Ocean::new(7, &hydw_02_sea(), Some(Meters::new(8.0)));
    let band = &ocean.bands[0];
    let n = band.cells();
    let l = band.size().value();
    let t = Seconds::new(12.5);
    let surface = band.surface(t);
    let spectrum = band.spectrum(t);
    let pi = core::f64::consts::PI;
    let f = |i: usize| f64::from(u32::try_from(i).unwrap_or(0));
    let wave = |i: usize| if i < n / 2 { f(i) } else { f(i) - f(n) };
    for (cx, cz) in [(0, 0), (5, 17), (40, 63)] {
        let (x, z) = (f(cx) * l / f(n), f(cz) * l / f(n));
        let direct: f64 = spectrum
            .iter()
            .enumerate()
            .map(|(b, h)| {
                let (kx, kz) = (2.0 * pi * wave(b % n) / l, 2.0 * pi * wave(b / n) / l);
                (*h * Complex::polar(1.0, kx * x + kz * z)).re
            })
            .sum();
        assert!((surface[cx + n * cz] - direct).abs() < 1e-9, "({cx}, {cz})");
    }
    assert!(Ocean::new(7, &hydw_02_sea(), Some(Meters::new(8.0))) == ocean);
    assert!(Ocean::new(8, &hydw_02_sea(), Some(Meters::new(8.0))) != ocean);
}

/// In 8 m of water the sea (`H_s` about 3 m) is under the breaking limit `0.78 h` = 6.24 m and keeps its height; in
/// 2 m it is held to exactly 1.56 m.
#[test]
fn hydw_02_shallow_water_holds_the_sea_to_the_breaking_limit() {
    let free = Ocean::new(3, &hydw_02_sea(), Some(Meters::new(8.0))).significant_height().value();
    assert!(free > 2.8 && free < 3.2, "{free}");
    let held = Ocean::new(3, &hydw_02_sea(), Some(Meters::new(2.0))).significant_height().value();
    assert!((held - 1.56).abs() < 1e-12, "{held}");
}
