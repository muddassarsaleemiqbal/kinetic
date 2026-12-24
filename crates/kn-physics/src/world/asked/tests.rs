//! What is found once a step for all who ask is what passing over everything finds, whatever was done to the world
//! since: stepped, a body moved by hand, one removed, one added.

use kn_body::Place;
use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};

/// Asks for every body's pairs and for what stands on twenty ways, and holds each answer to a pass over everything.
fn as_a_pass_over_all(w: &World, bodies: &[BodyId]) {
    for body in 0..w.bodies.len() {
        let mut found = Vec::new();
        w.each_pair_of(body, |k| found.push(k));
        let pairs = w.contacts.pairs().iter().enumerate();
        let all: Vec<usize> = pairs.filter(|(_, p)| p.a == body || p.b == body).map(|(k, _)| k).collect();
        assert_eq!(found, all, "body {body}");
    }
    let mut met = 0;
    for k in 0..20 {
        let a = 0.7 * f64::from(k);
        let (out, up) = (DVec3::new(a.cos(), 0.0, a.sin()), (0.2 + 0.1 * f64::from(k)) * DVec3::Y);
        let way = (4.0 * out + up, up - 3.0 * out);
        let mut first: Option<(usize, f64)> = None;
        for (i, body) in w.bodies.iter().enumerate().skip(2) {
            if !matches!(body.place, Place::Removed)
                && let Some(share) = kn_contact::probe::struck(body, w.pose_of(i), way, 0.05)
                && first.is_none_or(|(_, s)| share < s)
            {
                first = Some((i, share));
            }
        }
        let first = first.map(|(i, share)| (w.body_id(i), share));
        assert_eq!(w.first_between(bodies[1], way, Meters::new(0.05), &[bodies[0]]), first, "way {k}");
        met += usize::from(first.is_some());
    }
    assert!((5..20).contains(&met), "{met} of 20 ways met a body");
}

#[test]
fn what_is_found_once_a_step_is_what_a_pass_over_everything_finds() {
    let mut w = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    let mut bodies = vec![w.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(-0.5 * DVec3::Y))).unwrap()];
    for k in 0..29 {
        let at =
            DVec3::new(0.35 * f64::from(k % 3) - 0.35, 0.25 + 0.41 * f64::from(k / 9), 0.45 * f64::from(k / 3 % 3));
        let far = if k == 0 { DVec3::X * 8.0 } else { DVec3::ZERO };
        let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::WOOD, Pose::at(at + far));
        bodies.push(w.add_body(&desc).unwrap());
    }
    for step in 0..12 {
        as_a_pass_over_all(&w, &bodies);
        match step {
            4 => w.teleport(bodies[9], Pose::at(DVec3::new(-2.0, 1.0, 1.0)), DVec3::ZERO, DVec3::ZERO).unwrap(),
            6 => assert!(w.remove_body(bodies[14])),
            8 => {
                let desc =
                    BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.6)), Material::WOOD, Pose::at(DVec3::Y * 3.0));
                bodies.push(w.add_body(&desc).unwrap());
            }
            _ => {}
        }
        as_a_pass_over_all(&w, &bodies);
        for _ in 0..5 {
            w.step();
        }
    }
    assert!(w.contacts.pairs().len() > 20, "{} pairs", w.contacts.pairs().len());
}
