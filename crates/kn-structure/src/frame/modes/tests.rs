use core::f64::consts::PI;

use kn_body::Material;
use kn_math::{DMat3, DVec3};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Seconds};

use super::{DAMPING, Response};
use crate::frame::{Beam, Frame, Load, Node, Scratch};
use crate::{Member, Section};

/// A 0.1 m steel cube: 7.85 kg, its own inertia `m s² / 6`.
const MASS: f64 = 7.85;
const PITCH: f64 = 0.1;
const SIDE: f64 = 0.06;
/// Blevins, *Formulas for Natural Frequency and Mode Shape*, 1979, table 8-1: a free-free beam's first `λ L`.
const FREE_FREE: f64 = 4.730_040_7;

fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap())
}

/// A free row of `n` welded cubes along x.
fn row(n: usize) -> Frame {
    let i = KilogramMetersSquared::new(MASS * PITCH * PITCH / 6.0);
    let nodes: Vec<Node> =
        (0..n).map(|k| Node { at: DVec3::X * PITCH * real(k), mass: Kilograms::new(MASS), inertia: [i; 3] }).collect();
    let side = Meters::new(SIDE);
    let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL };
    let beams: Vec<Beam> = (1..n).map(|k| Beam { a: k - 1, b: k, member }).collect();
    Frame::new(nodes, &beams).unwrap()
}

/// The first bending frequency of a free-free Euler-Bernoulli beam, `ω = (λL)² √(E I / (μ L⁴))` (Blevins, table
/// 8-1), for the row's mass per length `μ = m / p` over its length `n p` (each part standing for a pitch).
fn bending(n: usize) -> f64 {
    let (e, i) = (Material::STEEL.youngs_modulus.value(), SIDE.powi(4) / 12.0);
    let (mu, l) = (MASS / PITCH, PITCH * real(n));
    FREE_FREE * FREE_FREE * (e * i / (mu * l.powi(4))).sqrt()
}

/// A free row of 41 cubes bends first at the free-free beam's frequency, in either direction across it (the
/// section is square, so the two are one frequency).
#[test]
fn a_free_rows_first_modes_bend_at_the_free_free_beams_frequency() {
    let n = 41;
    let frame = row(n);
    let modes = frame.modes(3, &mut Scratch::default());
    assert_eq!(modes.len(), 3);
    let expected = bending(n);
    for mode in modes.iter().take(2) {
        let w = mode.omega().value();
        assert!((w / expected - 1.0).abs() < 0.01, "{w} rad/s against {expected}");
        // Across the row, not along it: no part moves along x.
        let along: f64 = (0..n).map(|i| mode.shape(i).0.x.abs()).fold(0.0, f64::max);
        let across: f64 = (0..n).map(|i| mode.shape(i).0.length()).fold(0.0, f64::max);
        assert!(along < 1e-6 * across, "{along} along against {across} across");
    }
    // Mass-normal and orthogonal to the rigid motions: no momentum.
    for mode in &modes {
        let momentum: DVec3 = (0..n).map(|i| mode.shape(i).0 * MASS).sum();
        let norm: f64 = (0..n).map(|i| MASS * mode.shape(i).0.length_squared()).sum();
        assert!(momentum.length() < 1e-9, "{momentum}");
        assert!(norm <= 1.0 + 1e-9, "{norm}");
    }
}

/// STR-16: a harmonic force on the first mode, `F₀ sin Ω t`, held over each step as its mean, settles to the dynamic
/// load factor `1 / √((1 − r²)² + (2 ζ r)²)` times the static response, `r = Ω / ω` (Clough & Penzien, *Dynamics of
/// Structures*, 2nd ed., 1993, eq. 3-21), within 1 %, at the core's step and below it.
#[test]
fn a_harmonic_load_on_the_first_mode_takes_the_dynamic_load_factor() {
    let n = 41;
    let frame = row(n);
    let modes = frame.modes(1, &mut Scratch::default());
    let mode = modes.first().unwrap();
    let w = mode.omega().value();
    let end = n - 1;
    let dir = mode.shape(end).0.normalize();
    let unit = mode.force(&[Load { node: end, force: dir, moment: DVec3::ZERO }], DVec3::ZERO);
    let (core, fine) = (1.0 / 240.0, 1.0 / 960.0);
    for (r, h) in [(0.5, fine), (0.9, fine), (1.0, core), (1.0, fine), (1.1, fine), (2.0, fine)] {
        let big = 1000.0;
        let omega = r * w;
        let mut response = Response::new(&modes);
        // Settled after `20 / (ζ ω)` (the transient down by e⁻²⁰), then fitted over the last ten periods.
        let settle = 20.0 / (DAMPING * w);
        let span = 10.0 * 2.0 * PI / omega;
        let mut normal = DMat3::ZERO;
        let mut right = DVec3::ZERO;
        for k in 0_u32.. {
            let (t0, t1) = (f64::from(k) * h, f64::from(k + 1) * h);
            if t0 >= settle + span {
                break;
            }
            let mean = big * (libm::cos(omega * t0) - libm::cos(omega * t1)) / (omega * h);
            let load = Load { node: end, force: dir * mean, moment: DVec3::ZERO };
            response.step(&modes, (&[load], DVec3::ZERO), Seconds::new(h), DAMPING);
            if t0 >= settle {
                let basis = DVec3::new(libm::sin(omega * t1), libm::cos(omega * t1), 1.0);
                normal += DMat3::from_cols(basis * basis.x, basis * basis.y, basis * basis.z);
                right += basis * response.displacement(0);
            }
        }
        let fit = normal.inverse() * right;
        let amplitude = fit.x.hypot(fit.y);
        let stat = big * unit / (w * w);
        let factor = 1.0 / ((1.0 - r * r).powi(2) + (2.0 * DAMPING * r).powi(2)).sqrt();
        let got = amplitude / stat;
        assert!((got / factor - 1.0).abs() < 0.01, "r {r}, h {h}: {got} against {factor}");
    }
}

/// A mode's force from the frame turning is the work its parts' centrifugal forces `−m ω × (ω × r)` and gyroscopic
/// moments `−ω × (D ω)` do on its shape (the inertial loads of a turning body: Goldstein, *Classical Mechanics*, 3rd ed.,
/// 2002, §4.10, and Euler's equations, §5.5), summed part by part.
#[test]
fn a_modes_force_from_turning_is_its_parts_inertial_loads_work() {
    let n = 12;
    // A bent row, so its parts are not all on one line and every term counts.
    let i = KilogramMetersSquared::new(MASS * PITCH * PITCH / 6.0);
    let nodes: Vec<Node> = (0..n)
        .map(|k| {
            let x = real(k) * PITCH;
            Node { at: DVec3::new(x, 0.3 * x * x, 0.1 * x), mass: Kilograms::new(MASS + real(k)), inertia: [i; 3] }
        })
        .collect();
    let side = Meters::new(SIDE);
    let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL };
    let beams: Vec<Beam> = (1..n).map(|k| Beam { a: k - 1, b: k, member }).collect();
    let frame = Frame::new(nodes.clone(), &beams).unwrap();
    let mass: f64 = nodes.iter().map(|n| n.mass.value()).sum();
    let centre: DVec3 = nodes.iter().map(|n| n.at * n.mass.value()).sum::<DVec3>() / mass;
    let omega = DVec3::new(1.3, -2.1, 0.7);
    for mode in frame.modes(3, &mut Scratch::default()) {
        let mut want = 0.0;
        for (k, node) in nodes.iter().enumerate() {
            let (u, t) = mode.shape(k);
            let r = node.at - centre;
            let d = DVec3::splat(i.value());
            want += u.dot(-node.mass.value() * omega.cross(omega.cross(r))) + t.dot(-omega.cross(d * omega));
        }
        let got = mode.force(&[], omega);
        assert!((got - want).abs() <= 1e-12 * want.abs().max(1.0), "{got} against {want}");
    }
}

/// Spawn at rest (`damage-wear-structure.md` §7.2 (3), #59): a group that starts under a steady load starts at its
/// static response `p / ω²` (a damped oscillator's equilibrium, by hand) and stays there, where one started
/// undeformed rings to `1 + e^(−πζ/√(1 − ζ²))` times it (the step load's first peak: Chopra, *Dynamics of
/// Structures*, 4th ed., 2012, §4.3, with damping), as if the load had been dropped on it.
#[test]
fn a_group_spawned_under_a_steady_load_starts_at_rest() {
    let n = 41;
    let frame = row(n);
    let modes = frame.modes(1, &mut Scratch::default());
    let mode = modes.first().unwrap();
    let w = mode.omega().value();
    let end = n - 1;
    let load = Load { node: end, force: mode.shape(end).0.normalize() * 1000.0, moment: DVec3::ZERO };
    let stat = mode.force(&[load], DVec3::ZERO) / (w * w);
    let h = Seconds::new(1.0 / 960.0);
    let mut dropped = Response::new(&modes);
    let mut rested = Response::resting(&modes, (&[load], DVec3::ZERO));
    let (mut peak, mut most) = (0.0_f64, 0.0_f64);
    for _ in 0..2000 {
        dropped.step(&modes, (&[load], DVec3::ZERO), h, DAMPING);
        rested.step(&modes, (&[load], DVec3::ZERO), h, DAMPING);
        peak = peak.max(dropped.displacement(0) / stat);
        most = most.max((rested.displacement(0) / stat - 1.0).abs());
        assert!(rested.excess(&modes).all(|x| x.abs() < 1e-9 * stat.abs()));
    }
    let first = 1.0 + libm::exp(-PI * DAMPING / (1.0 - DAMPING * DAMPING).sqrt());
    assert!((peak / first - 1.0).abs() < 0.01, "{peak} against {first}");
    assert!(most < 1e-12, "{most}");
}
