//! The scheduled contact search (`world/active.rs`, decisions §37) against a full search every step: two worlds
//! stepped alike, one with every search full, must agree on every contact and every sleep decision at every step.

use kn_math::DVec3;

use super::ground;
use super::settle::cabin;
use crate::{BodyDesc, Material, Pose, Settings, Shape, World};

/// A log cabin of scene G's members settles and sleeps, a 2 kg block dropped on it at 2 s wakes part of it, a 5 kg
/// box is poured into a mass at 1 % a step from 3 s, and it settles again, `span` steps a search. Returns the first
/// step the two worlds differ at, if one does, and the searches the scheduled world made on its schedule.
fn lockstep(span: usize) -> (Option<u32>, u64) {
    let settings = Settings { detect_steps: span, ..Settings::default() };
    let mut worlds = [World::new(settings), World::new(settings)];
    worlds[1].set_full_detection(true);
    let mut bucket = Vec::new();
    for w in &mut worlds {
        ground(w);
        cabin(w);
        let shape = Shape::cuboid(DVec3::splat(0.2));
        bucket
            .push(w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(1.0, 0.1, 0.0)))).unwrap());
    }
    for step in 0..1440_u32 {
        for (w, &b) in worlds.iter_mut().zip(&bucket) {
            if step == 480 {
                let at = DVec3::new(0.0, 0.5, 0.0);
                w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.0635)), Material::STEEL, Pose::at(at)))
                    .unwrap();
            }
            if step >= 720 && step % 4 == 0 {
                let m = 62.8 * (1.0 + 0.01 * f64::from(step - 716) / 4.0);
                let i = kn_units::KilogramMetersSquared::new(m * 0.04 / 6.0);
                let mass = crate::MassProperties {
                    mass: kn_units::Kilograms::new(m),
                    inertia: [i; 3],
                    volume: kn_units::CubicMeters::new(0.008),
                };
                w.set_mass(b, mass);
            }
            w.step();
        }
        if worlds[0].detection_print() != worlds[1].detection_print() {
            return (Some(step), worlds[0].scheduled_searches());
        }
    }
    (None, worlds[0].scheduled_searches())
}

/// One step a search: the awake bodies' pairs alone are found again while the rest sleeps, and the set is the full
/// search's, bit for bit, through the pile's sleep, the block's blow, the pour and the pile's sleep again.
#[test]
fn the_scheduled_search_finds_what_a_full_one_does() {
    let (differ, scheduled) = lockstep(1);
    assert_eq!(differ, None);
    assert!(scheduled > 100, "only {scheduled} searches on the schedule");
}

/// Four steps a search: a search whose every pair keeps its manifold turns its points without colliding them, and
/// the set is the full search's, bit for bit.
#[test]
fn kept_manifolds_turned_are_what_a_full_search_finds() {
    let (differ, scheduled) = lockstep(4);
    assert_eq!(differ, None);
    assert!(scheduled > 10, "only {scheduled} searches kept whole");
}
