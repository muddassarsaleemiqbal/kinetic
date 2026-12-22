//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material};
use kn_shell::camera::Flyer;
use kn_shell::{Cast, Moment, Paint, Placed, Stage};

use crate::sim::{LabRes, Overlay};

/// The largest body framed when a scene opens, m³: the grounds and roads are left out.
const FRAMED: f64 = 2000.0;

/// A material's paint; a person's clothed limbs and boots (rubber's density) in a work jacket's orange.
fn paint(material: &Material) -> Paint {
    let own = Paint::of(material);
    if (material.density.value() - 1100.0).abs() < 200.0 && material.friction <= 0.7 {
        return own.coloured([226, 120, 40]);
    }
    own
}

/// Frames a scene just built: the camera back and above the box its bodies span (the grounds and roads left out),
/// looking at its middle.
pub(crate) fn frame(mut lab: ResMut<LabRes>, mut camera: Query<&mut Flyer>) {
    let lab = &mut lab.0;
    let world = lab.site.world();
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    let small = world.bodies().filter(|b| world.shape(*b).is_some_and(|s| s.volume().value() < FRAMED));
    for pose in small.filter_map(|b| world.pose(b)) {
        (lo, hi) = (lo.min(pose.position), hi.max(pose.position));
    }
    if lo.x <= hi.x
        && let Ok(mut flyer) = camera.single_mut()
    {
        let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(5.0));
        flyer.aim(middle + DVec3::new(0.0, 0.5 * size, 0.9 * size), middle);
    }
    lab.drawn = true;
}

/// Draws the scene's bodies where the solver has them: those put in since (a fallen worker's replacement, a crowd
/// person promoted) too, and none it no longer holds.
pub(crate) fn show(lab: Res<LabRes>, mut cast: Cast<BodyId>) {
    let world = lab.0.site.world();
    let bodies =
        world.bodies().filter_map(|b| Some((b, Placed::of(&world.pose(b)?), (world.shape(b)?, world.material(b)?))));
    cast.show(bodies, |(shape, material), wardrobe| Some(wardrobe.plain(shape, paint(&material))));
}

/// A river's water, and its middle, world.
#[derive(Component)]
pub(crate) struct River(DVec3);

/// How far the water stands in from its channel's faces and under its bank's top, m: two faces in one place flicker.
const INSET: f64 = 0.01;

/// Puts in the water of the scene just built, seen through, and takes the last scene's out.
pub(crate) fn rivers(
    lab: Res<LabRes>,
    old: Query<Entity, With<River>>,
    mut commands: Commands,
    (mut meshes, mut materials): (ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>),
) {
    for e in &old {
        commands.entity(e).despawn();
    }
    for (middle, size) in lab.0.site.walkers().filter_map(|w| w.lane.water_box()) {
        let size = (size - DVec3::splat(2.0 * INSET)).as_vec3();
        let paint = StandardMaterial {
            base_color: Color::srgba(0.16, 0.36, 0.42, 0.55),
            perceptual_roughness: 0.1,
            alpha_mode: AlphaMode::Blend,
            ..default()
        };
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::from_size(size))),
            MeshMaterial3d(materials.add(paint)),
            Transform::default(),
            River(middle),
        ));
    }
}

/// Keeps the water where it is as the picture's own middle moves.
pub(crate) fn flow(stage: Res<Stage>, mut water: Query<(&River, &mut Transform)>) {
    for (river, mut at) in &mut water {
        at.set_if_neq(Transform::from_translation(stage.point(river.0)));
    }
}

/// A ring laid on the ground, or a line, drawn over the bench.
#[derive(Clone, Copy, Debug)]
struct Mark {
    /// The overlay it belongs to.
    of: Overlay,
    /// Its ends; a ring's middle twice.
    ends: [DVec3; 2],
    /// A ring's radius, m.
    ring: Option<f32>,
    colour: Color,
}

/// The overlays' marks at the last two beats.
#[derive(Resource, Default)]
pub(crate) struct Marks {
    before: Vec<Mark>,
    now: Vec<Mark>,
}

/// The overlays: on balance, each full body's centre of mass on the ground (a white ring) and its capture point
/// (`x + v / ω`, ω = √(g / h), a yellow ring) joined by a line; on reach, a line from each worker's shoulders to their
/// hands.
pub(crate) fn mark(lab: Res<LabRes>, mut marks: ResMut<Marks>) {
    use kn_person::body::{Joint, Segment};
    let marks = &mut *marks;
    core::mem::swap(&mut marks.before, &mut marks.now);
    marks.now.clear();
    let lab = &lab.0;
    let world = lab.site.world();
    let people = lab
        .site
        .walkers()
        .map(|w| &w.person)
        .chain(lab.site.riders().map(|r| &r.person))
        .chain(lab.site.drivers().map(|d| &d.person))
        .chain(lab.site.climbers().map(|c| &c.person));
    let (white, yellow, cyan) = (Color::WHITE, Color::srgb(1.0, 0.85, 0.1), Color::srgb(0.3, 0.9, 1.0));
    for p in people {
        let (c, v) = p.centre_of_mass(world);
        if let Some(feet) = p.ankles(world) {
            let h = (c.y - feet.y).max(0.3);
            let omega = kn_math::det::sqrt(9.806_65 / h);
            let ground = DVec3::new(c.x, feet.y - 0.08, c.z);
            let capture = ground + DVec3::new(v.x, 0.0, v.z) / omega;
            let of = Overlay::Balance;
            marks.now.extend([
                Mark { of, ends: [ground; 2], ring: Some(0.05), colour: white },
                Mark { of, ends: [capture; 2], ring: Some(0.07), colour: yellow },
                Mark { of, ends: [ground, capture], ring: None, colour: yellow },
            ]);
        }
        for (shoulder, hand) in [(Joint::ShoulderLeft, Segment::HandLeft), (Joint::ShoulderRight, Segment::HandRight)] {
            let hand = p.body(hand).and_then(|b| world.pose(b)).map(|q| q.position);
            if let Some((s, h)) = p.anchor(world, shoulder).zip(hand) {
                marks.now.push(Mark { of: Overlay::Reach, ends: [s, h], ring: None, colour: cyan });
            }
        }
    }
}

/// Draws the marks of the overlay asked for, where they are at the picture's moment.
pub(crate) fn overlay(
    lab: Res<LabRes>,
    marks: Res<Marks>,
    (stage, moment): (Res<Stage>, Res<Moment>),
    mut gizmos: Gizmos,
) {
    let flat = Isometry3d::new(Vec3::ZERO, Quat::from_rotation_x(core::f32::consts::FRAC_PI_2));
    // Someone who came or went changes whose mark is whose: then they are drawn where they are.
    let before = if marks.before.len() == marks.now.len() { &marks.before } else { &marks.now };
    for (b, n) in before.iter().zip(&marks.now).filter(|(_, n)| n.of == lab.0.overlay) {
        let ([b0, b1], [n0, n1]) = (b.ends, n.ends);
        let (from, to) = (stage.point(moment.between(b0, n0)), stage.point(moment.between(b1, n1)));
        match n.ring {
            Some(radius) => {
                gizmos.circle(Isometry3d { translation: from.into(), ..flat }, radius, n.colour);
            }
            None => gizmos.line(from, to, n.colour),
        }
    }
}
