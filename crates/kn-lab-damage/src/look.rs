//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material, Shape};
use kn_shell::camera::Flyer;
use kn_shell::draw::flat_mesh;
use kn_shell::{Cast, Paint, Placed};

use kn_stress::damage::Part;
use kn_units::Meters;

use crate::sim::Lab;

/// The largest body framed when a scene opens, m³: the grounds and roads are left out.
const FRAMED: f64 = 2000.0;

/// The least the camera frames, m, and with a fire in view: its flames stand metres high.
const NEAREST: f64 = 5.0;
const FIRES: f64 = 11.0;

/// What the bench draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A solver's body.
    Body(BodyId),
    /// A loose part, by its place in the bench's list.
    Part(usize),
    /// A part of the fire yard, by its id.
    Fire(usize),
}

/// A part of the fire yard's colour.
const fn colour(part: Part) -> [u8; 3] {
    match part {
        Part::Diesel => [92, 74, 40],
        Part::Foam => [236, 238, 240],
        Part::Flame => [250, 138, 26],
        Part::Rubber => [40, 40, 44],
        Part::Plastic => [214, 206, 180],
        Part::Char => [18, 17, 16],
        Part::Case => [70, 104, 150],
        Part::Oil => [38, 28, 16],
        Part::Coolant => [66, 176, 120],
        Part::Road => [98, 98, 102],
        Part::Wall => [176, 172, 164],
    }
}

/// The dented surfaces as last drawn, a body each.
#[derive(Resource, Default)]
pub(crate) struct Skins(Vec<(BodyId, Vec<[DVec3; 3]>)>);

/// Frames a scene just built: the camera back and above the box its moving bodies and
/// loose parts span (all of its bodies if none moves; the grounds and roads left out), looking at its middle.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut skins: ResMut<Skins>, mut camera: Query<&mut Flyer>) {
    let world = lab.rig.world();
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    let small = world.bodies().filter(|&b| world.shape(b).is_some_and(|s| s.volume().value() < FRAMED));
    let moves = world.bodies().any(|b| world.mass(b).is_some());
    let small = small.filter(|&b| !moves || world.mass(b).is_some()).filter_map(|b| world.pose(b));
    for pose in small.chain(lab.rig.parts().into_iter().map(|(_, pose)| pose)) {
        let p = pose.position;
        (lo, hi) = (lo.min(p), hi.max(p));
    }
    if lo.x <= hi.x
        && let Ok(mut flyer) = camera.single_mut()
    {
        let least = if lab.rig.burning().is_empty() { NEAREST } else { FIRES };
        let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(least));
        flyer.aim(middle + DVec3::new(0.0, 0.5 * size, 0.9 * size), middle);
    }
    skins.0.clear();
    lab.drawn = true;
}

/// Draws the bench's bodies where the solver has them, those that came in since too and none it no longer holds, and its
/// loose parts as unit cubes stretched to their sizes, as many as there are now (members kink in two); and puts a dented
/// body's new face on it as it changes.
pub(crate) fn show(lab: Res<Lab>, mut skins: ResMut<Skins>, mut cast: Cast<Thing>) {
    let world = lab.rig.world();
    let bodies = world.bodies().filter_map(|b| {
        let look = (world.shape(b)?, Paint::of(&world.material(b)?));
        Some((Thing::Body(b), Placed::of(&world.pose(b)?).whirling(world.velocity(b)?.1), look))
    });
    let cube = (Shape::cuboid(DVec3::ONE), Paint::of(&Material::ALUMINIUM));
    let parts = lab.rig.parts().into_iter().enumerate();
    let parts = parts.map(|(i, (size, pose))| (Thing::Part(i), Placed::of(&pose).scaled(size.as_vec3()), cube));
    let burning = lab.rig.burning().into_iter().map(|p| {
        let shape = if p.part == Part::Flame {
            Shape::Sphere { radius: Meters::new(0.5) }
        } else if p.round {
            Shape::Cylinder { radius: Meters::new(0.5), half_length: Meters::new(0.5) }
        } else {
            Shape::cuboid(DVec3::ONE)
        };
        let paint = Paint { rgb: colour(p.part), metal: false };
        (Thing::Fire(p.id), Placed::of(&p.pose).scaled(p.size.as_vec3()), (shape, paint))
    });
    cast.show(bodies.chain(parts).chain(burning), |(shape, paint), wardrobe| Some(wardrobe.plain(shape, paint)));
    let worn = core::mem::take(&mut skins.0);
    for body in world.bodies() {
        let Some(skin) = world.skin(body) else { continue };
        let surface = skin.surface();
        if worn.iter().find(|(b, _)| *b == body).is_none_or(|(_, last)| *last != surface) {
            let corners = surface.iter().flatten().map(|p| p.as_vec3().to_array()).collect();
            let count = u32::try_from(3 * surface.len()).unwrap_or(0);
            cast.wear(Thing::Body(body), flat_mesh(corners, (0..count).collect()));
        }
        skins.0.push((body, surface));
    }
}
