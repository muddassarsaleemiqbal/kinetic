//! A string of vehicles on slackless knuckles, the head struck: the couplers' forces against the longitudinal wave
//! solution of a lumped train, a chain of equal masses on equal springs (Timoshenko, *Vibration Problems in
//! Engineering*, §§ on the vibration of a string of masses; Cole, *Handbook of Railway Vehicle Dynamics*, ch.
//! "Longitudinal train dynamics").

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_rail::coupler::{Draft, Knuckle, TYPE_E};
use kn_units::{Meters, Newtons, NewtonsPerMeter, Seconds};
use libm::{cos, sin, sqrt};

use super::vehicles::{APART, MASS, vehicle};
use crate::{Coupler, Hitch};

/// The shank, as in the knuckle tests: `E A / L` of a steel bar 150 by 120 mm over 0.6 m.
const SHANK: f64 = 210.0e9 * 0.15 * 0.12 / 0.6;
/// Vehicles in the string.
const COUNT: usize = 10;

/// A string's couplers: the gear, the chain's spring (the gear's in series with the shank, as far as the blow is
/// carried), and the head's speed.
#[derive(Clone, Copy)]
struct Case {
    gear: Draft,
    spring: f64,
    speed: f64,
}

/// `rail.md` §5.2's gear struck at 4 mm/s: every blow stays under its 100 kN preload (`v √(k M)` is 56 kN at most),
/// so the steel alone carries it.
fn steel() -> Case {
    let gear =
        Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 };
    Case { gear, spring: SHANK, speed: 0.004 }
}

/// A gear with no preload and no friction, its loading line elastic both ways (returned all of its work), struck at
/// 1 m/s: the blow strokes it, under its solid stop, and the chain's spring is the gear's 24.4 MN/m in series with the
/// shank.
fn elastic() -> Case {
    let gear =
        Draft { preload: Newtons::new(1.0), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 1.0 };
    let slope = (2.0e6 - 1.0) / 0.082;
    Case { gear, spring: slope * SHANK / (slope + SHANK), speed: 1.0 }
}

/// The chain's buff force in coupler `j` (between vehicles `j` and `j + 1`) at `t`, the head given `SPEED` at rest:
/// free-free modes `φₙ(i) = cos(nπ(i + ½)/N)` at `ωₙ = 2 √(k/M) sin(nπ/2N)`, each started by the head's share of
/// the blow, `q̇ₙ(0) = φₙ(0) v / (N/2)`; the rigid mode carries no force.
fn wave(case: Case, j: usize, t: f64) -> f64 {
    #[expect(clippy::as_conversions, reason = "a count in a test's hand calculation")]
    let n_all = COUNT as f64;
    let w0 = sqrt(case.spring / MASS);
    let mut force = 0.0;
    for n in 1..COUNT {
        #[expect(clippy::as_conversions, reason = "indices in a test's hand calculation")]
        let (nf, jf) = (n as f64, j as f64);
        let phi = |i: f64| cos(nf * core::f64::consts::PI * (i + 0.5) / n_all);
        let w = 2.0 * w0 * sin(nf * core::f64::consts::PI / (2.0 * n_all));
        let q = phi(0.0) * case.speed / (n_all / 2.0) * sin(w * t) / w;
        force += case.spring * (phi(jf) - phi(jf + 1.0)) * q;
    }
    force
}

/// Each coupler's largest buff force over `span` seconds, stepped at `step`, and the wave solution's.
fn peaks(case: Case, step: f64, span: f64) -> Vec<(f64, f64)> {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, step: Seconds::new(step), ..Settings::default() });
    #[expect(clippy::as_conversions, reason = "a count in a test")]
    let bodies: Vec<_> =
        (0..COUNT).map(|i| vehicle(&mut w, APART * i as f64, if i == 0 { case.speed } else { 0.0 })).collect();
    let knuckle = Knuckle { slack: Meters::new(0.0), gear: case.gear, shear: TYPE_E };
    let mut couplers: Vec<Coupler> = bodies
        .windows(2)
        .map(|p| {
            let ends = [Hitch { body: p[0], point: DVec3::X * 5.5 }, Hitch { body: p[1], point: DVec3::X * -5.5 }];
            Coupler::new(&mut w, ends, knuckle, NewtonsPerMeter::new(SHANK)).unwrap()
        })
        .collect();
    let mut found = vec![(0.0_f64, 0.0_f64); COUNT - 1];
    let mut t = 0.0;
    while t < span {
        for c in &mut couplers {
            assert!(c.prepare(&mut w));
        }
        w.step();
        t += step;
        for (j, c) in couplers.iter_mut().enumerate() {
            c.finish(&w);
            assert!(case.gear.preload.value() < 2.0 || c.closure().value() == 0.0, "coupler {j}'s gear stroked");
            let fine = (0..20).map(|s| wave(case, j, t - step + step * f64::from(s) / 20.0)).fold(0.0, f64::max);
            found[j] = (found[j].0.max(-c.pull().value()), found[j].1.max(fine.max(wave(case, j, t))));
        }
    }
    found
}

/// The worst of every coupler's peak against the wave solution's, stepped at `step`, over the time the blow takes to
/// run down the string and back (`2 N / ω₀`).
fn worst(case: Case, step: f64) -> f64 {
    #[expect(clippy::as_conversions, reason = "a count in a test")]
    let span = 2.0 * COUNT as f64 / sqrt(case.spring / MASS);
    let found = peaks(case, step, span);
    let worst = found.iter().map(|(s, h)| (s - h).abs() / h).fold(0.0, f64::max);
    eprintln!("at {:.0} Hz, worst {worst:.4}: {found:.0?}", 1.0 / step);
    worst
}

/// Each finer step is nearer the wave solution, and the finest within `tolerance` of it.
fn converges(case: Case, steps: &[f64], tolerance: f64) {
    let mut last = f64::INFINITY;
    for &step in steps {
        let now = worst(case, step);
        assert!(now < last, "no nearer at {:.0} Hz: {now} after {last}", 1.0 / step);
        last = now;
    }
    assert!(last < tolerance, "{last} at the finest step");
}

/// A blow carried by gears that stroke (the chain's fastest mode `2 ω₀` at 11 Hz): every coupler's peak within RL-06's
/// 5 % of the wave solution's at the game's 240 Hz, and nearer as the step shortens, within 0.02 % at 4.8 kHz. With the
/// gears' force read at the step's end (Newmark, `γ = 1`) the step spread the blow: 3 % at the head, 45 % at the tail
/// (decisions §329; issue #129).
#[test]
fn a_struck_string_on_stroking_gears_carries_the_wave_solutions_peaks() {
    converges(elastic(), &[1.0 / 240.0, 1.0 / 960.0, 1.0 / 4800.0], 0.0002);
    let game = worst(elastic(), 1.0 / 240.0);
    assert!(game < 0.05, "{game} at the game's step");
}

/// A blow under the gears' preload, carried by the shanks' steel alone (the fastest mode at 179 Hz): within 5 % of the
/// wave solution once the step is 96 kHz, every gear unstroked. Before the fix (decisions §329) the slackless
/// couplers met the blow a step late, on the pull side, and each closed its gear past the preload.
#[test]
fn a_struck_string_on_the_steel_carries_the_wave_solutions_peaks() {
    converges(steel(), &[1.0 / 960.0, 1.0 / 4800.0, 1.0 / 24000.0, 1.0 / 96000.0], 0.05);
}
