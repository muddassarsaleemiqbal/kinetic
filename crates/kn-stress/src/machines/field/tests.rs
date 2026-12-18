//! DT-04 on soil: the 18F/6R powershift's group steps under load with the tractor ploughing loam on its tyres.

use kn_drivetrain::differential::Bias;

use super::*;

/// The drawbar pull's window, steps: 0.1 s, as on the stand (`docs/decisions.md` §310).
const WINDOW: usize = 24;

/// What a group step under load did to the pull and the engine.
#[derive(Debug)]
struct Step {
    /// The pull's mean over the window before the step, N.
    before: f64,
    /// The least of the window's mean from the step until 0.2 s after the box locked, N.
    least: f64,
    /// The engine's least speed over that time, rpm.
    engine: f64,
    /// The group and range after, from 1.
    after: (usize, usize),
}

/// Steps `f`'s tractor by `by` once it has run to `at` s, and follows the step until 1.5 s after.
fn group_step(f: &mut Field, at: f64, by: isize) -> Step {
    f.run(at - f.time() - 0.1);
    let mut window = [0.0; WINDOW];
    for slot in &mut window {
        f.step();
        *slot = f.reading(0).pull;
    }
    let before = window.iter().sum::<f64>() / 24.0;
    f.shift(0, by);
    let (mut least, mut engine, mut locked) = (f64::INFINITY, f64::INFINITY, None);
    let end = f.time() + 1.5;
    let mut k = 0;
    while f.time() < end {
        f.step();
        let r = f.reading(0);
        if let Some(slot) = window.get_mut(k % WINDOW) {
            *slot = r.pull;
        }
        k += 1;
        engine = engine.min(r.engine_rpm);
        if locked.is_none_or(|t| r.time < t + 0.2) {
            least = least.min(window.iter().sum::<f64>() / 24.0);
        }
        if locked.is_none() && !r.shifting {
            locked = Some(r.time);
        }
    }
    let r = f.reading(0);
    Step { before, least, engine, after: (r.group, r.range) }
}

/// DT-04 on loam: the tractor ploughs with three 40 cm bottoms 20 cm deep in group 3, range 2, about 7 km/h at 17 %
/// slip, its rear tyres carrying 28 kN each about 53 mm deep. Stepped up to group 4 under load at 8 s and back down to
/// 3 at 12 s, the drawbar pull over its 0.1 s window never falls below 70 % of what it was (Renius, *Fundamentals of
/// Tractor Design*, 2020, ch. 6) and the engine stays above 80 % of rated speed: no stall.
#[test]
fn dt04_the_powershift_steps_under_load_with_the_tractor_ploughing_loam() {
    let mut f = Field::one(Kind::tractor(Bias::Open, Plough::THREE)).unwrap();
    let up = group_step(&mut f, 8.0, 1);
    let mid = f.reading(0);
    let down = group_step(&mut f, 12.0, -1);
    let end = f.reading(0);
    println!("up: {up:?} ({:.3}); in group 4: {mid:?}", up.least / up.before);
    println!("down: {down:?} ({:.3}); in group 3: {end:?}", down.least / down.before);
    for (name, s, want) in [("up", &up, (4, 2)), ("down", &down, (3, 2))] {
        assert!(s.before > 14_000.0, "{name}: the plough drew {} N", s.before);
        assert!(s.least >= 0.7 * s.before, "{name}: the pull fell to {}", s.least / s.before);
        assert!(s.engine > 0.8 * 2200.0, "{name}: the engine sagged to {} rpm", s.engine);
        assert_eq!(s.after, want, "{name}");
    }
    assert!(end.speed > 1.0 && end.slip > 0.0 && end.slip < 0.3, "ploughing at {} m/s, slip {}", end.speed, end.slip);
}
