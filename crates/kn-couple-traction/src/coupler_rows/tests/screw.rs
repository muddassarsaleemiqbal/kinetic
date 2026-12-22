//! Two 20 t vehicles joined by a screw coupling between EN 15551 side buffers (`rail.md` §5.1): a buff impact on the
//! buffers gives back their returned share, a snatch on the hook its spring's whole work, a hard snatch breaks it, and a
//! vehicle rolling beside the other is stopped by its buffers' heads.

use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_rail::coupler::{Draft, Screw};
use kn_units::{Meters, Newtons, NewtonsPerMeter};
use libm::sqrt;

use super::vehicles::{MASS, closing, pair, separation};
use crate::{Buffered, Buffers, Hitch};

/// The screw's slack as screwed up.
const SLACK: f64 = 0.010;
/// Its drawgear's stiffness (`rail.md` §5.1: 2.5 to 4 MN/m).
const DRAW: f64 = 3.0e6;
/// A buffer's plunger and casing: a steel section of 100 cm² over 2 m, `E A / L` with `E` 210 GPa.
pub(super) const PLUNGER: f64 = 210.0e9 * 0.01 / 2.0;

/// Dry heads' friction (`rail.md` §5.1).
const DRY: f64 = 0.35;

/// A category A buffer: 105 mm to 1 MN from nothing, giving back 35 % (EN 15551; as `kn_rail`'s own test).
pub(super) fn spring() -> Draft {
    Draft { preload: Newtons::new(0.0), solid: Newtons::new(1.0e6), stroke: Meters::new(0.105), returned: 0.35 }
}

/// The vehicles, the first moving at `v`; hooks a metre apart and buffer heads touching 0.875 m either side.
fn coupled(v: f64, step: f64) -> (World, [BodyId; 2], Buffered) {
    let (mut w, [a, b]) = pair(v, step);
    let at = |body, x: f64, z: f64| Hitch { body, point: DVec3::new(x, 0.0, z) };
    let hooks = [at(a, 5.5, 0.0), at(b, -5.5, 0.0)];
    let heads = [[at(a, 6.0, 0.875), at(b, -6.0, 0.875)], [at(a, 6.0, -0.875), at(b, -6.0, -0.875)]];
    let screw = Screw { slack: Meters::new(SLACK), stiffness: NewtonsPerMeter::new(DRAW), proof: Newtons::new(850e3) };
    let buffers = Buffers { heads, spring: spring(), plunger: NewtonsPerMeter::new(PLUNGER), friction: DRY };
    let c = Buffered::new(&mut w, hooks, screw, &buffers).unwrap();
    (w, [a, b], c)
}

fn step_once(w: &mut World, c: &mut Buffered) {
    assert!(c.prepare(w));
    w.step();
    c.finish(w);
}

/// The hand's buff impact at 1 m/s: half the pair's relative energy `¼ m v²` into each buffer, whose spring closes to
/// `g` with `k g² / 2 + F² / (2 K) = E`, `F = k g`, the plunger's part last; each gives back 0.35 of its spring's work
/// and all of its plunger's.
fn hand() -> (f64, f64) {
    let d = spring();
    let k = d.solid.value() / d.stroke.value();
    let energy = 0.25 * MASS / 2.0;
    let (mut lo, mut hi) = (0.0, d.stroke.value());
    for _ in 0..200 {
        let g = (lo + hi) / 2.0;
        let f = k * g;
        if k * g * g / 2.0 + f * f / (2.0 * PLUNGER) > energy { hi = g } else { lo = g }
    }
    let g = (lo + hi) / 2.0;
    let plunger = (k * g) * (k * g) / (2.0 * PLUNGER);
    let back = 2.0 * (0.35 * (energy - plunger) + plunger);
    (g, sqrt(back / (0.25 * MASS)))
}

/// One buff impact at 1 m/s stepped at `step`: the buffers' deepest closure and the speed the pair parts at.
fn buff(step: f64) -> (f64, f64) {
    let (mut w, bodies, mut c) = coupled(1.0, step);
    let (mut deepest, mut touched) = (0.0_f64, false);
    loop {
        step_once(&mut w, &mut c);
        let [left, right] = c.closures().map(Meters::value);
        let [l, r] = c.pushes().map(Newtons::value);
        assert!((left - right).abs() <= 1e-9 * left.max(1e-9) && (l - r).abs() <= 1e-6 * l.max(1.0));
        assert!(c.pull().value().abs() < 1e-9, "the hook pushed");
        deepest = deepest.max(left);
        // Parted: back past where the heads met, before the hook takes the slack up.
        let parted = separation(&w, bodies) >= 0.0;
        if parted && touched {
            assert!(l.abs() < 1e-9, "a parted buffer pushed");
            return (deepest, -closing(&w, bodies));
        }
        touched |= !parted;
    }
}

/// Meeting at 1 m/s, the buffers close by the hand's depth and the pair parts at its speed, as the step shortens.
#[test]
fn buffers_give_back_their_share() {
    let (g, v) = hand();
    let mut errors = [f64::INFINITY; 2];
    for step in [1.0 / 240.0, 1.0 / 960.0, 1.0 / 4800.0] {
        let (deepest, parting) = buff(step);
        eprintln!(
            "at {:.0} Hz: closure {deepest:.6} m against {g:.6}; parting {parting:.5} m/s against {v:.5}",
            1.0 / step
        );
        let now = [(deepest - g).abs() / g, (parting - v).abs() / v];
        assert!(now[0] <= errors[0] && now[1] <= errors[1], "no nearer at {step}: {now:?} after {errors:?}");
        errors = now;
    }
    assert!(errors[0] < 0.01 && errors[1] < 0.015, "{errors:?}");
}

/// Snatched apart at 0.5 m/s, the hook stretches past its slack by `v √(μ / k)` (`μ` half a vehicle) and returns the
/// pair at the speed it parted with, its spring having no loss of its own: nor has the step, whose force is the spring's
/// mean over it (`World::average_external_row`, issue #129). It is seen only as each step ends, so its furthest point may
/// be missed by half a step, `(ω h)² / 8` of it.
#[test]
fn a_snatch_on_the_hook_is_elastic() {
    let omega = sqrt(DRAW / (MASS / 2.0));
    let stretch = 0.5 / omega;
    for step in [1.0 / 240.0, 1.0 / 4800.0] {
        let (mut w, bodies, mut c) = coupled(-0.5, step);
        let (mut furthest, mut pulled) = (0.0_f64, false);
        let returning = loop {
            step_once(&mut w, &mut c);
            let x = separation(&w, bodies);
            furthest = furthest.max(x);
            let free = x <= SLACK;
            if free && pulled {
                assert!(c.pull().value().abs() < 1e-9, "a slack hook pulled");
                break closing(&w, bodies);
            }
            pulled |= !free;
        };
        let (reach, back) = (stretch, 0.5);
        let seen = (omega * step) * (omega * step) / 8.0 + 1e-6;
        let over = furthest - SLACK;
        eprintln!(
            "at {:.0} Hz: stretch {over:.6} m against {reach:.6}; back at {returning:.5} m/s against {back:.5}",
            1.0 / step
        );
        assert!((over - reach).abs() < seen * reach, "stretch {over} against {reach}");
        assert!((returning - back).abs() < 1e-6 * back, "back at {returning} against {back}");
        assert!(!c.broken());
    }
}

/// The hook breaks at 1.25 times its 850 kN proof load: a 3 m/s snatch stretches it to 0.52 MN, a 7 m/s one would to
/// 1.21 MN and breaks it, after which it pulls nothing.
#[test]
fn a_hard_snatch_breaks_the_hook() {
    for (v, breaks) in [(3.0, false), (7.0, true)] {
        let (mut w, _, mut c) = coupled(-v, 1.0 / 240.0);
        for _ in 0..240 {
            step_once(&mut w, &mut c);
        }
        assert_eq!(c.broken(), breaks, "at {v} m/s");
        if breaks {
            assert!(c.pull().value().abs() < 1e-9);
        }
    }
}

/// Pressed together by 200 kN, the second rolling on the line at 0.2 rad/s: the heads, 0.875 m to either side, slide on
/// one another and turn the two with `μ N 0.875` each way until they roll as one, `ω I / 2 / (μ N 0.875)` later and half
/// as fast, and hold there. Parted, they roll freely.
#[test]
fn buffer_heads_stop_a_vehicle_rolling_beside_the_other() {
    const PRESS: f64 = 200.0e3;
    const ROLL: f64 = 0.2;
    let (mut w, [a, b], mut c) = coupled(0.0, 1.0 / 240.0);
    let press = |w: &mut World, force: f64| {
        for (body, x) in [(a, force), (b, -force)] {
            let at = w.pose(body).unwrap().position;
            w.apply_force(body, DVec3::X * x, at);
        }
    };
    // Pressed on slowly, so that the friction springs close and stand.
    for i in 0..1_200 {
        press(&mut w, PRESS * (f64::from(i) / 900.0).min(1.0));
        step_once(&mut w, &mut c);
    }
    let pushes = c.pushes().map(Newtons::value);
    assert!((pushes[0] + pushes[1] - PRESS).abs() < 0.02 * PRESS, "{pushes:?}");
    // Set rolling by a couple in one step.
    let at = w.pose(b).unwrap().position;
    for side in [1.0, -1.0] {
        w.apply_force(b, DVec3::Y * (side * 0.5 * MASS * 10.0 * ROLL * 240.0), at + DVec3::NEG_Z * side);
    }
    press(&mut w, PRESS);
    step_once(&mut w, &mut c);
    let roll = |w: &World, body| w.velocity(body).unwrap().1.x;
    let torque = DRY * PRESS * 0.875;
    let stop = 0.5 * ROLL * MASS * 10.0 / torque;
    let mut t = 0.0;
    while roll(&w, b) - roll(&w, a) > 0.01 * ROLL && t < 10.0 * stop {
        press(&mut w, PRESS);
        step_once(&mut w, &mut c);
        t += 1.0 / 240.0;
    }
    eprintln!("rolling as one after {t:.3} s against {stop:.3}");
    assert!((t - stop).abs() < 0.03 * stop + 1.0 / 240.0, "{t} s against {stop}");
    for _ in 0..240 {
        press(&mut w, PRESS);
        step_once(&mut w, &mut c);
    }
    assert!((roll(&w, a) - 0.5 * ROLL).abs() < 0.02 * ROLL && (roll(&w, b) - 0.5 * ROLL).abs() < 0.02 * ROLL);
}
