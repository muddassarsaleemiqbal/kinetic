//! PER-18 (b)'s facade part: a 30 s input script replayed gives the same bits on every run and thread count, and a
//! copy taken midway carries on identically (the in-memory save's parity).

use kn_math::{DVec3, det};
use kn_person_body::Build;
use kn_person_crowd::routes::{Route, scatter};
use kn_person_crowd::{Crowd, LodPolicy};
use kn_person_physio::Activity;
use kn_person_physio::thermal::Surroundings;
use kn_units::{Kelvin, MetersPerSecond};

use super::PersonWorld;
use crate::input::{Buttons, PersonInput};

fn ground(x: f64, z: f64) -> f64 {
    0.5 * det::sin(x / 20.0) + 0.3 * det::cos(z / 15.0)
}

/// A world of the player and a small crowd on streets about them.
fn world() -> PersonWorld {
    let routes: Vec<Route> = (0..20_u32)
        .filter_map(|k| {
            let z = -400.0 + 40.0 * f64::from(k);
            Route::new(&[DVec3::new(-500.0, 0.0, z), DVec3::new(500.0, 0.0, z)])
        })
        .collect();
    let plans = scatter(11, 2_000, &routes);
    let mut w = PersonWorld::new(Crowd::new(routes, &plans, LodPolicy::DESIGN));
    w.add(Build::REFERENCE);
    w
}

/// The scripted input at step `k`: walk, turn, sprint, crouch, wheel up, stop, in turn, like the agent player's
/// walk/climb/cab/probe script's keys and mouse.
fn script(k: u32) -> PersonInput {
    let second = k / 240;
    let mut i = PersonInput { move_axes: [0.0, 1.0], ..PersonInput::default() };
    match second % 6 {
        0 => i.look_delta = [0.002, 0.0],
        1 => i.buttons = Buttons::SPRINT,
        2 => i.buttons = Buttons::CROUCH,
        3 => i.wheel_delta = i16::from(k.is_multiple_of(240)),
        4 => i.move_axes = [0.0, 0.0],
        _ => i.look_delta = [-0.001, 0.0005],
    }
    i
}

/// Runs steps `from..to` of the script on `w`, walking the player by its intent.
fn play(w: &mut PersonWorld, from: u32, to: u32, player: &mut DVec3) {
    let id = super::PersonId(0);
    let mut changes = Vec::new();
    for k in from..to {
        w.latch(id, &script(k));
        let v = w.intent(id).map_or(DVec3::ZERO, |i| i.velocity);
        *player += v / 240.0;
        let speed = MetersPerSecond::new(v.length());
        let around = Surroundings::still_air(Kelvin::from_celsius(5.0).unwrap_or(Kelvin::STANDARD_AMBIENT));
        w.expose(id, Activity::moving(speed), around, around.temperature);
        w.step(*player, &ground, &mut changes);
    }
}

/// PER-18 (b), the facade's part: 30 s of the script twice gives the same hash; on 1 and 8 threads the same; a copy
/// taken at 12 s and carried on gives the same as the run straight through.
#[test]
fn per_18_replay_is_bit_identical() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap_or_else(|e| panic!("{e}"));
        pool.install(|| {
            let mut w = world();
            let mut p = DVec3::ZERO;
            play(&mut w, 0, 7_200, &mut p);
            (w.hash(), p.x.to_bits(), p.z.to_bits())
        })
    };
    let a = run(1);
    let b = run(8);
    let c = run(1);
    assert_eq!(a, b);
    assert_eq!(a, c);

    let mut w = world();
    let mut p = DVec3::ZERO;
    play(&mut w, 0, 2_880, &mut p);
    let mut saved = w.clone();
    let mut q = p;
    play(&mut w, 2_880, 7_200, &mut p);
    play(&mut saved, 2_880, 7_200, &mut q);
    assert_eq!(w.hash(), saved.hash());
    assert_eq!(w.hash(), a.0);
    let snap = w.snapshot(&ground);
    eprintln!(
        "after 30 s: player at ({:.2}, {:.2}), {} crowd walkers drawn, levels {:?}",
        p.x,
        p.z,
        snap.crowd.len(),
        w.crowd().counts()
    );
    assert!(!snap.crowd.is_empty() && snap.people.len() == 1);
    // The sprint in second 1 cost more than the walk; the physiology ran once a second.
    assert!(w.readout(super::PersonId(0)).is_some_and(|r| r.mist && r.metabolic.value() > 100.0));
}
