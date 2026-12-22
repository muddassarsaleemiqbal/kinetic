//! A 20 t vehicle run into a buffer stop on its EN 15551 buffers: sliding on its rails, built fast, and pushed to its
//! run's end.

use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::screw::{PLUNGER, spring};
use super::vehicles::{MASS, pair};
use crate::{BufferStop, Hitch};

const GRIP: f64 = 200e3;

/// The vehicle at `v` with its heads half a metre off a stop gripping with `grip` over `run`.
fn stop(v: f64, h: f64, (grip, run): (f64, f64)) -> (World, BodyId, BufferStop) {
    let (mut w, [a, b]) = pair(v, h);
    assert!(w.remove_body(b));
    let at = |z: f64| Hitch { body: a, point: DVec3::new(6.0, 0.0, z) };
    let steel = (spring(), NewtonsPerMeter::new(PLUNGER));
    let shoes = (Newtons::new(grip), Meters::new(run));
    let face = (DVec3::new(6.5, 0.0, 0.0), DVec3::X);
    let s = BufferStop::new(&mut w, [at(0.875), at(-0.875)], steel, face, shoes).unwrap();
    (w, a, s)
}

/// Steps it `seconds`; the most both buffers pushed with together.
fn run(w: &mut World, s: &mut BufferStop, h: f64, seconds: f64) -> f64 {
    let (mut t, mut most) = (0.0, 0.0_f64);
    while t < seconds {
        assert!(s.prepare(w));
        w.step();
        s.finish(w);
        most = most.max(s.pushes().iter().map(|p| p.value()).sum());
        t += h;
    }
    most
}

/// A buffer's work closing to `force`: its spring's, `F² / 2 k`, and its plunger's.
fn taken(force: f64) -> f64 {
    let k = spring().solid.value() / spring().stroke.value();
    force * force * (1.0 / k + 1.0 / PLUNGER) / 2.0
}

/// At 5 m/s the vehicle's 250 kJ go into its two buffers up to 100 kN each and the rest into the shoes at 200 kN, so
/// the stop is pushed `(½ m v² − 2 E_b) / F` along; it is never pushed harder, and the vehicle is let go backward with the
/// buffers' returned share and no more. The same at 240 and 960 Hz.
#[test]
fn a_sliding_stop_takes_a_train_at_its_shoes_grip() {
    let energy = 0.5 * MASS * 25.0;
    let hand = (energy - 2.0 * taken(GRIP / 2.0)) / GRIP;
    for h in [1.0 / 240.0, 1.0 / 960.0] {
        let (mut w, a, mut s) = stop(5.0, h, (GRIP, 10.0));
        let most = run(&mut w, &mut s, h, 3.0);
        let back = -w.velocity(a).unwrap().0.x;
        let given = 0.5 * MASS * back * back / (2.0 * taken(GRIP / 2.0));
        println!(
            "{:.4} m along against {hand:.4}, {most:.0} N, back at {back:.3} m/s, {given:.3} of the buffers'",
            s.slid().value()
        );
        assert!((s.slid().value() / hand - 1.0).abs() < 0.02);
        assert!(most < GRIP * (1.0 + 1e-6));
        assert!(back > 0.0 && given < 0.45, "{given}");
    }
}

/// A stop built into the ground takes the same vehicle on its buffers alone, at 1 m/s inside their stroke, and at 5 m/s
/// against their solid stops; one with 0.5 m of run is pushed that far and then stands as fast.
#[test]
fn a_fast_stop_takes_it_on_the_buffers_alone() {
    let h = 1.0 / 960.0;
    let (mut w, _, mut s) = stop(1.0, h, (0.0, 0.0));
    let soft = run(&mut w, &mut s, h, 1.5);
    // `½ m v²` in two buffers: `F = v √(m / 2 (1/k + 1/K)⁻¹)` each.
    let k = spring().solid.value() / spring().stroke.value();
    let hand = 2.0 * libm::sqrt(MASS / 2.0 / (1.0 / k + 1.0 / PLUNGER));
    assert!((soft / hand - 1.0).abs() < 0.02, "{soft} N against {hand}");
    let (mut w, _, mut s) = stop(5.0, h, (0.0, 0.0));
    let hard = run(&mut w, &mut s, h, 1.0);
    let (mut w, a, mut s) = stop(5.0, h, (GRIP, 0.5));
    let end = run(&mut w, &mut s, h, 1.5);
    println!("fast {hard:.0} N, at its run's end {end:.0} N and {:.3} m", s.slid().value());
    assert!(hard > 2.0e6 && end > GRIP && end < hard);
    assert!((s.slid().value() - 0.5).abs() < 0.03 && w.velocity(a).unwrap().0.x < 0.0);
}
