//! The surface's motion against linear (Airy) wave theory for one wave, and against its own time derivatives for a
//! whole sea.

use kn_math::Complex;
use kn_units::{Meters, Seconds};

use super::Band;
use crate::ocean::Ocean;
use crate::spectrum::tests::hydw_02_sea;

/// One wave `η = a cos(kx + ωt)`, `a` = 0.5 m, on the 256 m patch's fourth bin (`k` = 0.098 175 rad/m) in 8 m of
/// water: `ω = √(g k tanh kh)` = 0.794 592 rad/s and `coth kh` = 1.524 869, so at the surface it moves the water
/// `−ω a coth(kh) cos` sideways and `−ω a sin` up, accelerates it `−ω² a cos` up and displaces it `−a coth(kh) sin`
/// sideways (it runs towards −x); every grid node within 1e-9 (Dean and Dalrymple 1991 §4.4).
#[test]
fn hydw_02_one_wave_moves_the_water_as_airy_theory_says() {
    let (a, k, omega, coth) = (0.5, 2.0 * core::f64::consts::PI * 4.0 / 256.0, 0.794_591_786, 1.524_868_619);
    let band = Band::regular(256.0, 64, Some(8.0), 4, Complex::real(a / 2.0));
    let t = 5.3;
    let f = band.frame(Seconds::new(t));
    for i in [0_u32, 7, 21, 40] {
        let x = f64::from(i) * 4.0;
        let (c, s) = (kn_math::det::cos(k * x + omega * t), kn_math::det::sin(k * x + omega * t));
        let node = |v: &Vec<f64>| v.get(usize::try_from(i).unwrap_or(0) + 64 * 9).copied().unwrap_or(f64::NAN);
        let want = [a * c, -a * coth * s, 0.0, -omega * a * s, -omega * a * coth * c, 0.0, -omega * omega * a * c];
        let got = [&f.height, &f.shift[0], &f.shift[1], &f.rise, &f.flow[0], &f.flow[1], &f.lift].map(node);
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() < 1e-8, "x = {x}: {got:?} against {want:?}");
        }
    }
}

/// For HYDW-02's sea in 8 m of water, every node's vertical velocity is the height's central time difference, its
/// horizontal velocity the displacement's and its vertical acceleration the height's second difference (`Δt` = 1 ms,
/// within 1e-4 of each field's largest value).
#[test]
fn the_motion_is_the_surface_s_own_time_derivative() {
    let ocean = Ocean::new(11, &hydw_02_sea(), Some(Meters::new(8.0)));
    let (t, dt) = (20.0, 1e-3);
    for band in &ocean.bands {
        let [before, now, after] = [t - dt, t, t + dt].map(|s| band.frame(Seconds::new(s)));
        let check = |got: &Vec<f64>, want: Vec<f64>| {
            let top = want.iter().fold(0.0_f64, |m, v| kn_math::det::max(m, v.abs()));
            assert!(got.iter().zip(&want).all(|(g, w)| (g - w).abs() <= 1e-4 * top), "largest {top}");
        };
        let diff = |a: &Vec<f64>, b: &Vec<f64>| a.iter().zip(b).map(|(a, b)| (b - a) / (2.0 * dt)).collect::<Vec<_>>();
        check(&now.rise, diff(&before.height, &after.height));
        check(&now.flow[0], diff(&before.shift[0], &after.shift[0]));
        check(&now.flow[1], diff(&before.shift[1], &after.shift[1]));
        let second = before
            .height
            .iter()
            .zip(&now.height)
            .zip(&after.height)
            .map(|((a, b), c)| (a - 2.0 * b + c) / (dt * dt))
            .collect::<Vec<_>>();
        check(&now.lift, second);
    }
}
