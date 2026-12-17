//! ST-06: a tank's slosh frequency and mass, a rail tank wagon's braking surge with and without baffles, and a
//! pick-up's starvation on a slope.

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_units::CubicMeters;

use super::{BAFFLED, BARE, Tank, TankSpec, volume};

const G: f64 = 9.81;
const DT: f64 = 1.0 / 240.0;

/// A rail tank wagon's barrel as a box, 14 × 2.6 × 2.6 m (about 95 m³), of diesel, half full, with `baffles`.
fn wagon(baffles: u16) -> Tank {
    let spec =
        TankSpec { size: DVec3::new(14.0, 2.6, 2.6), density: 840.0, baffles, pickup: DVec3::new(0.0, -1.28, 0.0) };
    Tank::new(spec, CubicMeters::new(0.5 * 14.0 * 2.6 * 2.6))
}

/// Brakes the wagon at `a` (m/s²) from rest for `seconds`; the sloshing force along it at every step, N.
fn brake(tank: &mut Tank, a: f64, seconds: f64) -> Vec<f64> {
    let f = DVec3::new(-a, G, 0.0);
    (0..(seconds / DT) as usize).map(|_| tank.advance(f, DT)[0].0.x).collect()
}

/// The closed forms (Abramson, SP-106 ch. 6): `ω² = (π g / L) tanh(π h / L)` and `m₁ = m (8/π³)(L/h) tanh(π h/L)`.
fn closed(span: f64, h: f64, m: f64) -> (f64, f64) {
    let t = (PI * h / span).tanh();
    ((PI * G / span * t).sqrt(), m * 8.0 / PI.powi(3) * span / h * t)
}

/// ST-06's frequency and mass (`machines-storage.md` §6.2). The mass is read off the force the moment braking starts
/// (the sloshing mass has not yet moved, so the tank feels `m₁ a` less than the rigid liquid's), the frequency off
/// the ringing's zero crossings over its first 30 s (before it decays into rounding); both within 1 % of the closed
/// forms, bare and with three baffles.
#[test]
fn st06_slosh_frequency_and_mass() {
    for baffles in [0_u16, 3] {
        let mut tank = wagon(baffles);
        let m = 840.0 * tank.liquid().value();
        let (omega, m1) = closed(14.0 / f64::from(baffles + 1), 1.3, m);
        let force = brake(&mut tank, 1.0, 120.0);
        // The force at the first two steps' ends, carried back to the instant braking starts.
        let first = 2.0 * force[0] - force[1];
        let crossings: Vec<f64> = force
            .windows(2)
            .enumerate()
            .filter(|(k, w)| w[0] < 0.0 && w[1] >= 0.0 && *k < 30 * 240)
            .map(|(k, w)| (k as f64 + w[0] / (w[0] - w[1])) * DT)
            .collect();
        let periods = (crossings.len() - 1) as f64;
        let wd = 2.0 * PI * periods / (crossings[crossings.len() - 1] - crossings[0]);
        let zeta = if baffles > 0 { BAFFLED } else { BARE };
        let measured = wd / (1.0 - zeta * zeta).sqrt();
        assert!((-first - m1).abs() < 0.01 * m1, "{baffles} baffles: m₁ {} vs {m1}", -first);
        assert!((measured - omega).abs() < 0.01 * omega, "{baffles} baffles: ω {measured} vs {omega}");
        println!(
            "ST-06: {baffles} baffles: ω {measured:.4} rad/s ({omega:.4}), m₁ {:.0} kg ({m1:.0}) of {m:.0} kg",
            -first
        );
    }
}

/// ST-06's surge: braking at 1.5 m/s², the wagon's peak load from its liquid above the steady `m a` is the sloshing
/// mass overshooting. Three baffles (shorter span, damping 0.30) cut it at least threefold.
#[test]
fn st06_baffles_cut_the_braking_surge() {
    let surge = |baffles: u16| {
        let mut tank = wagon(baffles);
        brake(&mut tank, 1.5, 60.0).into_iter().fold(0.0_f64, f64::max)
    };
    let (bare, baffled) = (surge(0), surge(3));
    let m = 840.0 * 0.5 * 14.0 * 2.6 * 2.6;
    assert!(bare > 3.0 * baffled, "surge {bare} N bare, {baffled} N baffled");
    println!(
        "ST-06: braking at 1.5 m/s², surge over m a = {:.0} kN: {:.1} kN bare, {:.1} kN with 3 baffles ({:.2}×)",
        m * 1.5 / 1e3,
        bare / 1e3,
        baffled / 1e3,
        bare / baffled
    );
}

/// ST-06's starvation: a 2 × 0.5 × 0.6 m tank 40 % full on a slope, its pick-up 0.9 m forward and 2 cm off the floor.
/// Nose up at `θ`, the surface is `y = c − x tan θ` over the floor, with `c = h` while it clears the front of the
/// floor and `c = √(2 A tan θ) − tan θ` (a wedge of area `A = 2 h`) once it meets it. The pick-up's depth below the
/// surface is `(c − x_p tan θ − y_p) cos θ`: settled at each angle from level to 17°, matched to 1e-9 m (and still
/// after a step held there), starving where it turns negative.
#[test]
fn st06_pickup_starves_at_the_exact_depth() {
    let spec =
        TankSpec { size: DVec3::new(2.0, 0.5, 0.6), density: 840.0, baffles: 0, pickup: DVec3::new(0.9, -0.23, 0.0) };
    let mut tank = Tank::new(spec, CubicMeters::new(0.4 * 2.0 * 0.5 * 0.6));
    let (h, area) = (0.2, 0.4);
    let (mut fed, mut starved) = (false, false);
    for k in 0..=170 {
        let theta = (f64::from(k) / 10.0).to_radians();
        let t = theta.tan();
        let c = if h - t >= 0.0 { h } else { (2.0 * area * t).sqrt() - t };
        let want = (c - 0.9 * t - 0.02) * theta.cos();
        let f = DVec3::new(G * theta.sin(), G * theta.cos(), 0.0);
        tank.settle(f);
        let got = tank.pickup_depth();
        assert!((got - want).abs() < 1e-9, "{:.1}°: depth {got} vs {want}", f64::from(k) / 10.0);
        let (n, d) = tank.surface();
        assert!((volume(n, d, spec.size) - 0.24).abs() < 1e-12);
        // Held there, a step changes nothing and the slosh adds no force: the rigid payload carries it all.
        let push = tank.advance(f, DT);
        assert!((tank.pickup_depth() - want).abs() < 1e-9);
        assert!(push.iter().all(|(force, _)| force.length() < 1e-9), "{push:?}");
        assert_eq!(tank.starved(), want <= 0.0);
        fed |= want > 0.0;
        starved |= want <= 0.0;
    }
    assert!(fed && starved);
}

/// Upside down, the liquid (0.2 m deep) lies on the roof and a pick-up 2 cm off the floor is 0.28 m clear of it; the
/// volume is held.
#[test]
fn an_upturned_tank_starves_its_pickup() {
    let spec =
        TankSpec { size: DVec3::new(1.0, 0.5, 0.5), density: 840.0, baffles: 0, pickup: DVec3::new(0.0, -0.23, 0.0) };
    let mut tank = Tank::new(spec, CubicMeters::new(0.1));
    assert!(!tank.starved());
    tank.advance(DVec3::new(0.0, -G, 0.0), DT);
    let (n, d) = tank.surface();
    assert!(tank.starved() && (volume(n, d, spec.size) - 0.1).abs() < 1e-12, "{n} {d}");
    assert!((tank.pickup_depth() + 0.28).abs() < 1e-9, "{}", tank.pickup_depth());
}
