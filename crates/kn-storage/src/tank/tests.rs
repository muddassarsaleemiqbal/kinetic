//! ST-06: a tank's slosh frequency and mass, a rail tank wagon's braking surge with and without baffles, and a
//! pick-up's starvation on a slope.

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_units::CubicMeters;

use super::{BAFFLED, BARE, Reach, Shape, Tank, TankSpec, volume};

const G: f64 = 9.81;
const DT: f64 = 1.0 / 240.0;

/// A rail tank wagon's barrel as a box, 14 × 2.6 × 2.6 m (about 95 m³), of diesel, half full, with `baffles`.
fn wagon(baffles: u16) -> Tank {
    let spec = TankSpec {
        shape: Shape::Box,
        walls: 0,
        size: DVec3::new(14.0, 2.6, 2.6),
        density: 840.0,
        baffles,
        pickup: DVec3::new(0.0, -1.28, 0.0),
    };
    Tank::new(spec, CubicMeters::new(0.5 * 14.0 * 2.6 * 2.6))
}

/// Brakes the wagon at `a` (m/s²) from rest for `seconds`; the sloshing force along it at every step, N.
fn brake(tank: &mut Tank, a: f64, seconds: f64) -> Vec<f64> {
    let f = DVec3::new(-a, G, 0.0);
    (0..(seconds / DT) as usize).map(|_| tank.advance(f, DT).push[0].0.x).collect()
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
    let spec = TankSpec {
        shape: Shape::Box,
        walls: 0,
        size: DVec3::new(2.0, 0.5, 0.6),
        density: 840.0,
        baffles: 0,
        pickup: DVec3::new(0.9, -0.23, 0.0),
    };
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
        let push = tank.advance(f, DT).push;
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
    let spec = TankSpec {
        shape: Shape::Box,
        walls: 0,
        size: DVec3::new(1.0, 0.5, 0.5),
        density: 840.0,
        baffles: 0,
        pickup: DVec3::new(0.0, -0.23, 0.0),
    };
    let mut tank = Tank::new(spec, CubicMeters::new(0.1));
    assert!(!tank.starved());
    tank.advance(DVec3::new(0.0, -G, 0.0), DT);
    let (n, d) = tank.surface();
    assert!(tank.starved() && (volume(n, d, spec.size) - 0.1).abs() < 1e-12, "{n} {d}");
    assert!((tank.pickup_depth() + 0.28).abs() < 1e-9, "{}", tank.pickup_depth());
}

/// A road tanker's barrel, 8 m of a 2 m cylinder, half full: sideways its liquid swings at `ω² R / g = 1.3557` (Lamb
/// §259; McIver 1989), `m₁ = m ω² d / g` of it with `d = 4 R / 3π`, pressing through the axis. A plane through the
/// middle halves it whichever way it leans; one that leans along it holds what its slices do.
#[test]
fn a_lying_barrel_swings_as_lamb_has_it() {
    let size = DVec3::new(8.0, 2.0, 2.0);
    let spec = TankSpec {
        shape: Shape::Lying,
        size,
        density: 840.0,
        baffles: 0,
        walls: 0,
        pickup: DVec3::new(0.0, -0.98, 0.0),
    };
    let mut tank = Tank::new(spec, CubicMeters::new(0.5 * spec.capacity().value()));
    let mode = tank.mode(1, G);
    assert!((mode.omega * mode.omega / G - 1.3557).abs() < 0.002, "{mode:?}");
    let m = 840.0 * tank.liquid().value();
    let first = tank.advance(DVec3::new(0.0, G, 1.0), 1e-6);
    let hand = 1.3557 * 4.0 / (3.0 * PI) * m;
    assert!((first.push[1].0.z - hand).abs() < 0.003 * hand && first.push[1].1.length() < 1e-9, "{first:?} for {hand}");
    assert!(first.moment.x.abs() < 1e-9);
    for lean in [DVec3::new(0.0, 0.8, 0.6), DVec3::new(0.1, 0.9, 0.3), DVec3::NEG_Y] {
        tank.settle(G * lean.normalize());
        assert!(tank.surface().1.abs() < 1e-9, "{:?}", tank.surface());
    }
    // A plane that rises 0.2 along, a third of a radius over the axis at the middle, by slices.
    let n = DVec3::new(-0.2, 1.0, 0.0).normalize();
    let slices: f64 = (0..8000)
        .map(|k| {
            let x = (f64::from(k) + 0.5) * 1e-3 - 4.0;
            let up = (0.3 + 0.2 * x).clamp(-1.0, 1.0);
            let phi = (-up).acos();
            1e-3 * (phi - phi.sin() * phi.cos())
        })
        .sum();
    let held = spec.volume(n, 0.3 * n.y);
    assert!((held - slices).abs() < 1e-5 * slices, "{held} for {slices}");
}

/// On a 5° bank a box's liquid goes `W² tan θ / 12 h` to the low side and half that times `tan θ` up, exactly: its weight's
/// moment about where it stood level is the whole force at that arm.
#[test]
fn a_banked_box_carries_its_liquids_weight_aside() {
    let size = DVec3::new(4.0, 1.5, 2.0);
    let spec =
        TankSpec { shape: Shape::Box, size, density: 1000.0, baffles: 0, walls: 0, pickup: DVec3::new(0.0, -0.7, 0.0) };
    let mut tank = Tank::new(spec, CubicMeters::new(4.0 * 2.0 * 0.6));
    let (sin, cos) = 5.0_f64.to_radians().sin_cos();
    let f = G * DVec3::new(0.0, cos, sin);
    tank.settle(f);
    let got = tank.advance(f, DT).moment;
    let aside = -4.0 * (sin / cos) / (12.0 * 0.6);
    let hand = DVec3::new(0.0, -0.5 * aside * sin / cos, aside).cross(-4800.0 * f);
    assert!((got - hand).length() < 1e-9 * hand.length(), "{got} for {hand}");
}

/// A liquid's centre and its surface's slope as it heaps up at one end, against slices of a box at every lean, a third and two thirds full;
/// and its lift is what the slope adds up to.
#[test]
fn a_box_heaps_its_liquid_up_as_slices_do() {
    let [l, high] = [6.0, 1.5];
    for h in [0.5, 1.0] {
        let reach = Reach::Span([l, h, high]);
        for slope in [0.05, 0.3, 0.6, 1.2, 5.0, 40.0] {
            let at = |middle: f64| {
                let (mut held, mut x, mut y) = (0.0, 0.0, 0.0);
                for k in 0..6000 {
                    let along = (f64::from(k) + 0.5) * 1e-3 - 0.5 * l;
                    let deep = (middle + slope * along).clamp(0.0, high);
                    held += deep * 1e-3;
                    x += along * deep * 1e-3;
                    y += 0.5 * deep * deep * 1e-3;
                }
                [held, x / held, y / held]
            };
            let (mut lo, mut hi) = (-200.0, 200.0);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if at(mid)[0] < h * l { lo = mid } else { hi = mid }
            }
            let [_, x, y] = at(lo);
            let (got, lift) = reach.at(reach.under(slope));
            assert!((reach.under(slope) - x).abs() < 1e-4 && (got / slope - 1.0).abs() < 1e-6, "{h} {slope}: {x}");
            assert!((lift - (y - 0.5 * h)).abs() < 1e-4, "{h} {slope}: {lift} for {y}");
        }
        assert!((reach.most() - 0.5 * l * (1.0 - h / high)).abs() < 1e-12);
    }
}

/// A bare tank half full, 4 ft high, braked at 0.25 g and at 0.5 g from full speed: Su's flow computation has its liquid press on its front end
/// with 0.52 and 1.06 of its weight at most, about 1 s after (in Ervin, Barnes and Wolfe, *Liquid Cargo Shifting and the Stability of Cargo Tank
/// Trucks*, UMTRI-85-35/2, 1985, table 3 and figure 10). Its length was not in what was read of it: 10 ft is taken.
#[test]
fn a_braked_tank_takes_what_su_worked_out() {
    let size = DVec3::new(3.05, 1.22, 1.5);
    let spec =
        TankSpec { shape: Shape::Box, size, density: 1000.0, baffles: 0, walls: 0, pickup: DVec3::new(0.0, -0.6, 0.0) };
    for (brakes, su) in [(0.25, 0.52), (0.5, 1.06)] {
        let mut tank = Tank::new(spec, CubicMeters::new(0.5 * spec.capacity().value()));
        let (mut most, mut when) = (0.0, 0.0);
        for n in 0..720 {
            let push = tank.advance(DVec3::new(-brakes * G, G, 0.0), DT).push[0].0.x;
            let whole = brakes + push / (1000.0 * tank.liquid().value() * G);
            if whole > most {
                (most, when) = (whole, f64::from(n) * DT);
            }
        }
        println!("{brakes} g: {most:.3} of its weight at {when:.2} s, Su {su}");
        assert!((most / su - 1.0).abs() < 0.2 && (0.5..1.3).contains(&when), "{most} at {when} s");
    }
}
