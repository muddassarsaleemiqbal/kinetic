//! HYDW-09: a boat at 10 m/s passing 15 m abeam of a skiff. The highest wave reaches the skiff as Kelvin's
//! `arcsin(1/3)` line passes it, the wave differs across the skiff's beam (so it rolls it), and no hull feels its own
//! wake.

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Newtons, Seconds};

use super::{Wake, amplitude, sample};

const G: f64 = 9.806_65;
const BOAT: u32 = 1;
const SKIFF: u32 = 2;

fn gravity() -> MetersPerSecondSquared {
    MetersPerSecondSquared::new(G)
}

/// The passage: the boat along `+x` at 10 m/s from 300 m before the skiff to 300 m past it; at each step, the boat's
/// `x` and the wake's rise at each of `points`.
fn passage(points: &[DVec3]) -> Vec<(f64, Vec<f64>)> {
    let mut wakes = vec![Wake::new(BOAT)];
    let dt = 0.02;
    (0..3000_u32)
        .map(|step| {
            let t = f64::from(step) * dt;
            let x = -300.0 + 10.0 * t;
            if let Some(wake) = wakes.first_mut() {
                wake.emit(DVec3::new(x, 0.0, 0.0), DVec3::new(10.0, 0.0, 0.0), Meters::new(1.0), Seconds::new(t));
            }
            let heights = points
                .iter()
                .map(|p| sample(&wakes, *p, Seconds::new(t), gravity(), Some(SKIFF)).height.value())
                .collect();
            (x, heights)
        })
        .collect()
}

#[test]
fn the_highest_wave_reaches_the_skiff_on_the_cusp_line() {
    let run = passage(&[DVec3::new(0.0, 0.0, 15.0)]);
    let (x, high) = run.iter().fold((0.0, 0.0), |(bx, bh), (x, h)| {
        let h = h.first().copied().unwrap_or(0.0).abs();
        if h > bh { (*x, h) } else { (bx, bh) }
    });
    let angle = det::atan2(15.0, x).to_degrees();
    let kelvin = det::asin(1.0 / 3.0).to_degrees();
    assert!(high > 0.1, "no wave reached the skiff: {high}");
    assert!((angle - kelvin).abs() <= 2.0, "the highest wave came at {angle}° against {kelvin}°");
}

#[test]
fn the_wake_rolls_the_skiff() {
    // The water rises differently a metre either side of the skiff's centre line.
    let run = passage(&[DVec3::new(0.0, 0.0, 14.0), DVec3::new(0.0, 0.0, 16.0)]);
    let most = run.iter().fold(0.0_f64, |m, (_, h)| match h.as_slice() {
        [a, b] => m.max((a - b).abs()),
        _ => m,
    });
    assert!(most > 0.05, "the wake hardly differs across the skiff: {most} m");
}

#[test]
fn no_hull_feels_its_own_wake_and_nothing_runs_ahead() {
    let mut wake = Wake::new(BOAT);
    for step in 0..200_u32 {
        let t = 0.05 * f64::from(step);
        wake.emit(DVec3::new(10.0 * t, 0.0, 0.0), DVec3::new(10.0, 0.0, 0.0), Meters::new(1.0), Seconds::new(t));
    }
    let (boat, now) = (DVec3::new(99.5, 0.0, 0.0), Seconds::new(9.95));
    let wakes = [wake];
    let own = sample(&wakes, boat - DVec3::new(20.0, 0.0, 0.0), now, gravity(), Some(BOAT));
    assert!(own.height.value() == 0.0 && own.velocity == DVec3::ZERO, "{own:?}");
    let behind = sample(&wakes, boat - DVec3::new(20.0, 0.0, 0.0), now, gravity(), None);
    assert!(behind.height.value().abs() > 1e-3, "{behind:?}");
    let ahead = sample(&wakes, boat + DVec3::new(20.0, 0.0, 0.0), now, gravity(), None);
    assert!(ahead.height.value().abs() < 1e-9, "{ahead:?}");
}

#[test]
fn wakes_sum_the_same_in_any_order() {
    let mut first = Wake::new(3);
    let mut second = Wake::new(1);
    for step in 0..40_u32 {
        let t = 0.25 * f64::from(step);
        let time = Seconds::new(t);
        first.emit(DVec3::new(8.0 * t, 0.0, 0.0), DVec3::new(8.0, 0.0, 0.0), Meters::new(0.5), time);
        second.emit(DVec3::new(0.0, 0.0, 6.0 * t), DVec3::new(0.0, 0.0, 6.0), Meters::new(0.3), time);
    }
    let point = DVec3::new(30.0, 0.0, 20.0);
    let a = sample(&[first.clone(), second.clone()], point, Seconds::new(10.0), gravity(), None);
    let b = sample(&[second, first], point, Seconds::new(10.0), gravity(), None);
    assert_eq!(a, b);
}

#[test]
fn the_amplitude_is_the_root_of_wave_resistance_over_rho_g_b() {
    let a = amplitude(Newtons::new(7466.4), Meters::new(3.6), KilogramsPerCubicMeter::new(1025.0), gravity());
    let hand = det::sqrt(7466.4 / (1025.0 * G * 3.6));
    assert!((a.value() - hand).abs() < 1e-15, "{a:?} against {hand}");
}
