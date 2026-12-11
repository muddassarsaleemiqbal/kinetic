//! The three-phase bench headless: its governor's response to a load step.

use bevy::prelude::KeyCode;
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::Seconds;

use super::{Ac, SPEED, build};
use crate::bench::{Bench, DT};
use crate::kit::Kit;

/// The bench in a world of its own, as the lab steps it.
fn bench() -> (World, Ac) {
    let mut world = World::new(Settings { step: Seconds::new(DT), substeps: 1, ..Settings::default() });
    let ground = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    world.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap();
    let ac = build::build(&mut Kit::new(&mut world, DVec3::ZERO)).unwrap();
    (world, ac)
}

fn step(world: &mut World, ac: &mut Ac) {
    let mut lines = Vec::new();
    ac.before(world, &mut lines);
    kn_couple::apply(world, &lines);
    world.step();
    ac.after(world);
}

/// ISO 8528-5:2013, table 4, performance class G2 (general-purpose sets): after a sudden load increase the
/// frequency may fall at most 10 % and must be back within its steady-state band within 5 s, and hold within that
/// band in the steady state. The band `β_f` ≤ 1.5 % is its total width, so ±0.75 % about rated (issue #55). The set
/// runs at 1,500 rpm with the lamps' 9 kW; the 24 kW heater bank, 80 % of its 30 kVA, is switched on at once.
///
/// The prime mover is a chopper-fed DC motor, with no combustion or turbocharger lag, so this checks the governor
/// and the coupling, not an engine-driven set (validation case MECH-06 needs the engine).
#[test]
fn the_governor_meets_iso_8528_5_class_g2_on_a_load_step() {
    const BAND: f64 = 0.0075;
    let (mut world, mut ac) = bench();
    ac.key(KeyCode::KeyG);
    // 20 s at 240 Hz.
    for _ in 0..4_800 {
        step(&mut world, &mut ac);
    }
    let before = ac.speed(&world);
    ac.key(KeyCode::KeyN);
    let (mut lowest, mut last_out, mut t) = (before, 0.0, 0.0);
    while t < 10.0 {
        step(&mut world, &mut ac);
        t += DT;
        let w = ac.speed(&world);
        lowest = lowest.min(w);
        if (w / SPEED - 1.0).abs() > BAND {
            last_out = t;
        }
    }
    let after = ac.speed(&world);
    println!(
        "before {:.1} rpm, lowest {:.1} rpm ({:.2} %), back in band after {last_out:.2} s, after {:.1} rpm",
        before * 30.0 / core::f64::consts::PI,
        lowest * 30.0 / core::f64::consts::PI,
        100.0 * (lowest / SPEED - 1.0),
        after * 30.0 / core::f64::consts::PI
    );
    assert!((before / SPEED - 1.0).abs() < BAND, "not at speed before the step");
    assert!(lowest / SPEED > 0.90, "fell {:.1} %", 100.0 * (1.0 - lowest / SPEED));
    assert!(last_out <= 5.0, "back in band only after {last_out:.2} s");
    assert!((after / SPEED - 1.0).abs() < BAND, "not back at speed");
}

/// Issue #22: the set standing (its shaft asleep at exactly 0 Hz, the unearthed generator side held to earth only
/// by its shunts) and then started must solve every step.
#[test]
fn the_bench_solves_every_step_standing_and_started() {
    let (mut world, mut ac) = bench();
    for i in 0..(240 * 30) {
        if i == 240 * 13 {
            ac.key(KeyCode::KeyG);
        }
        step(&mut world, &mut ac);
    }
    assert_eq!(ac.run.failures, 0);
    assert!((ac.speed(&world) / SPEED - 1.0).abs() < 0.015, "not at speed");
}
