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

/// The surface over a point is that of the water that has moved there: with a 0.5 m swell and a 5 cm chop wave, the
/// water starting at a node `x₀` common to both grids moves to `x₀ + D(x₀)`, and reading the surface there gives the
/// node's own height and velocity within 1e-5 once the fixed-point passes undo the displacement.
#[test]
fn the_surface_is_read_where_the_water_has_moved() {
    let swell = super::Band::regular(256.0, 64, Some(8.0), 4, Complex::real(0.25));
    let chop = super::Band::regular(32.0, 64, Some(8.0), 64 * 3, Complex::real(0.025));
    let frame = Ocean { bands: [swell, chop] }.frame(Seconds::new(3.0));
    let [s, c] = &frame.bands;
    for (i, j) in [(5_usize, 9_usize), (30, 41), (63, 0)] {
        let nodes = [i + 64 * j, (8 * i) % 64 + 64 * ((8 * j) % 64)];
        let both = |f: fn(&super::Frame) -> &Vec<f64>| {
            [s, c].iter().zip(nodes).map(|(b, n)| f(b).get(n).copied().unwrap_or(f64::NAN)).sum::<f64>()
        };
        let [x0, z0] = [i, j].map(|v| f64::from(u32::try_from(v).unwrap_or(0)) * 4.0);
        let (x, z) = (x0 + both(|f| &f.shift[0]), z0 + both(|f| &f.shift[1]));
        let got = frame.surface(x, z);
        assert!((got.height - both(|f| &f.height)).abs() < 1e-5, "{} against {}", got.height, both(|f| &f.height));
        assert!((got.velocity.x - both(|f| &f.flow[0])).abs() < 1e-5);
        assert!((got.velocity.y - both(|f| &f.rise)).abs() < 1e-5);
    }
}

/// Over one 0.5 m swell wave the normal tilts as the slope `∂η/∂x = −a k sin(kx + ωt)` says: where the water from
/// phase `−π/2` has moved (`x₀ + a coth kh`), the slope is `a k` and the normal `(−a k, 1, 0)` normalised; its tilt
/// is within 4 % (the 4 m grid's linear interpolation reads the slope as the chord of the cell the point falls in,
/// which for this 64 m wave, `kΔ` = 0.39, runs a few per cent low).
#[test]
fn the_normal_follows_the_slope() {
    let (a, k, omega, coth) = (0.5, 2.0 * core::f64::consts::PI * 4.0 / 256.0, 0.794_591_786, 1.524_868_619);
    let swell = super::Band::regular(256.0, 64, Some(8.0), 4, Complex::real(a / 2.0));
    let quiet = super::Band::regular(32.0, 64, Some(8.0), 0, Complex::ZERO);
    let t = 2.0;
    let frame = Ocean { bands: [swell, quiet] }.frame(Seconds::new(t));
    let x0 = (-core::f64::consts::FRAC_PI_2 - omega * t + 4.0 * core::f64::consts::PI) / k;
    let got = frame.normal(x0 + a * coth, 0.0);
    let want = kn_math::DVec3::new(-a * k, 1.0, 0.0).normalize();
    assert!((got.x / want.x - 1.0).abs() < 0.04 && got.z.abs() < 1e-12, "{got:?} against {want:?}");
}

/// HYDW-12: a second of the two-band sea at 60 frames a second, made by ten threads at once, each on its own, is the
/// same to the bit as made by one; its cost is printed.
#[test]
fn hydw_12_the_sea_is_the_same_on_any_thread() {
    let second = || {
        let ocean = Ocean::new(42, &hydw_02_sea(), None);
        (0..60_u32).fold(0xcbf2_9ce4_8422_2325_u64, |hash, k| {
            let frame = ocean.frame(Seconds::new(f64::from(k) / 60.0));
            let read = |hash: u64, x: &f64| (hash ^ x.to_bits()).wrapping_mul(0x0100_0000_01b3);
            frame.bands.iter().fold(hash, |hash, b| {
                let fields = [&b.height, &b.rise, &b.lift, &b.flow[0], &b.flow[1], &b.shift[0], &b.shift[1]];
                fields.into_iter().flatten().fold(hash, read)
            })
        })
    };
    let start = std::time::Instant::now();
    let one = second();
    println!("a frame of the sea: {:.3} ms", start.elapsed().as_secs_f64() * 1e3 / 60.0);
    let ten = std::thread::scope(|s| {
        let threads: Vec<_> = (0..10).map(|_| s.spawn(second)).collect();
        threads.into_iter().map(|t| t.join().unwrap()).collect::<Vec<_>>()
    });
    assert!(ten.iter().all(|h| *h == one), "{ten:x?} against {one:x}");
}

/// A sea runs the way its state heads: under a crest the water moves with the waves (Airy), so over the grid the height
/// times the flow along the heading averages `ω a² / 2` a wave, near `ω_e m₀` for the band's
/// mean wave, and across the heading little.
#[test]
fn a_sea_runs_the_way_it_heads() {
    for heading in [0.0, 2.2] {
        let sea = crate::SeaState { heading: kn_units::Radians::new(heading), spreading: 10.0, ..hydw_02_sea() };
        let ocean = Ocean::new(9, &sea, None);
        let frame = ocean.frame(Seconds::new(50.0));
        let (band, mean) = (&frame.bands[0], frame.means[0]);
        let along = |u: &[f64]| band.height.iter().zip(u).map(|(h, u)| h * u).sum::<f64>() / 4096.0;
        let [x, z] = [along(&band.flow[0]), along(&band.flow[1])];
        let (sin, cos) = kn_math::det::sin_cos(heading);
        let whole = mean.omega * mean.variance;
        let [ahead, aside] = [(x * cos + z * sin) / whole, (z * cos - x * sin) / whole];
        assert!((0.6..1.4).contains(&ahead) && aside.abs() < 0.3, "{heading}: {ahead} {aside}");
    }
}
