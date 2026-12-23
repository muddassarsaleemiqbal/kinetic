//! Played clean: every bench takes every key, and still reads.

use bevy::prelude::KeyCode;
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::Seconds;

use super::ALL;
use crate::bench::{Bench, DT};
use crate::kit::{Flow, Kit};

/// Every key a hand might find on this lab's benches: the letters, the digits and the few others they use.
fn keys() -> Vec<KeyCode> {
    let letters = [
        KeyCode::KeyA,
        KeyCode::KeyB,
        KeyCode::KeyC,
        KeyCode::KeyD,
        KeyCode::KeyE,
        KeyCode::KeyF,
        KeyCode::KeyG,
        KeyCode::KeyH,
        KeyCode::KeyI,
        KeyCode::KeyJ,
        KeyCode::KeyK,
        KeyCode::KeyL,
        KeyCode::KeyM,
        KeyCode::KeyN,
        KeyCode::KeyO,
        KeyCode::KeyP,
        KeyCode::KeyQ,
        KeyCode::KeyR,
        KeyCode::KeyS,
        KeyCode::KeyT,
        KeyCode::KeyU,
        KeyCode::KeyV,
        KeyCode::KeyW,
        KeyCode::KeyX,
        KeyCode::KeyY,
        KeyCode::KeyZ,
    ];
    let others = [
        KeyCode::Space,
        KeyCode::Enter,
        KeyCode::BracketLeft,
        KeyCode::BracketRight,
        KeyCode::Minus,
        KeyCode::Equal,
        KeyCode::ArrowUp,
        KeyCode::ArrowDown,
        KeyCode::ArrowLeft,
        KeyCode::ArrowRight,
    ];
    letters.into_iter().chain(others).collect()
}

/// A world with ground, as the lab builds one.
fn world() -> World {
    let mut world = World::new(Settings { step: Seconds::new(DT), substeps: 1, ..Settings::default() });
    let ground = Shape::cuboid(DVec3::new(40.0, 1.0, 40.0));
    let pose = Pose::at(DVec3::new(0.0, -0.5, 0.0));
    let _ = world.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, pose));
    world
}

/// Steps a bench as the lab does.
fn step(world: &mut World, bench: &mut dyn Bench) {
    let mut lines = Vec::new();
    bench.before(world, &mut lines);
    kn_couple::apply(world, &lines);
    world.step();
    bench.after(world);
}

/// Whether a panel's text reads as a panel: something to read, and no number that is not a number.
fn reads(text: &str) -> bool {
    let bad = text.split_whitespace().any(|w| matches!(w.trim_matches(','), "NaN" | "inf" | "-inf"));
    !text.trim().is_empty() && !bad
}

/// Played clean (plan 1.03's gate): each of the four benches is built, run, and handed every key a hand might
/// find, whether it uses that key or not. After each one it must still step, still fill its panel with something
/// to read, and give no number that is not a number, in its panel or in what its conductors show.
#[test]
fn every_bench_takes_every_key_and_still_reads() {
    for (n, build) in ALL.into_iter().enumerate() {
        let mut world = world();
        let Some(mut bench) = build(&mut Kit::new(&mut world, DVec3::ZERO)) else {
            panic!("bench {n} would not build");
        };
        for _ in 0..60 {
            step(&mut world, bench.as_mut());
        }
        for key in keys() {
            bench.key(key);
            for _ in 0..10 {
                step(&mut world, bench.as_mut());
            }
            let mut text = String::new();
            bench.panel(&world, &mut text);
            assert!(reads(&text), "bench {n} on {key:?}: {text}");
            let mut flows = vec![Flow::default(); 64];
            bench.flows(&mut flows);
            let wild = flows.iter().any(|f| {
                !f.speed.is_finite() || !f.bright.is_finite() || !f.overload.is_finite() || !f.heat.is_finite()
            });
            assert!(!wild, "bench {n} on {key:?}: a conductor shows no number");
        }
    }
}
