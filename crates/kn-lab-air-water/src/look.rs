//! How the bench's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Shape};
use kn_shell::camera::Flyer;
use kn_shell::{Cast, Paint, Placed};

use crate::props;
use crate::scenery::laid;
use crate::sim::Lab;

/// What a bench draws that moves or changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A solver's body.
    Body(BodyId),
    /// A loose part, by its place in the bench's list.
    Part(usize),
    /// The ice on a blade, by its place in the bench's list.
    Ice(usize),
    /// The bench's hull, drawn from its own shell.
    Hull,
    /// The bench's water.
    Water,
}

/// Ice's colour.
const ICE: [u8; 3] = [236, 244, 250];

/// What a thing is drawn from.
enum Look {
    Solid(Shape, Paint),
    Shell,
}

/// Frames a bench just built: the bench's own view, or for a scene the camera back and above the box its bodies span
/// (anything over 100 m across left out), looking at its middle. A bench whose act stands another model up is drawn
/// afresh, and the camera stays where it was flown to.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut cast: Cast<Thing>, mut camera: Query<&mut Flyer>) {
    cast.clear();
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    if let Some(world) = lab.rig.world() {
        let small = world.bodies().filter(|b| world.shape(*b).is_some_and(|s| s.volume().value() < 1e6));
        for pose in small.filter_map(|b| world.pose(b)) {
            (lo, hi) = (lo.min(pose.position), hi.max(pose.position));
        }
    }
    if !lab.laid
        && let Ok(mut flyer) = camera.single_mut()
    {
        if let Some((middle, back)) = lab.rig.view() {
            flyer.aim(middle + DVec3::new(0.0, 0.35 * back, 0.95 * back), middle);
        } else if lo.x <= hi.x {
            let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(20.0));
            flyer.aim(middle + DVec3::new(0.0, 0.35 * size, 0.8 * size), middle);
        }
        lab.followed = lab.rig.followed();
    }
    lab.span = (lo, hi);
    lab.drawn = true;
}

/// Draws the bench's bodies, its loose parts as boxes, its hull and its water, where it has them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Thing>) {
    let bodies = lab.rig.world().into_iter().flat_map(|world| {
        world.bodies().filter_map(move |b| {
            let material = world.material(b)?;
            let paint = Paint::of(&material);
            // Ice thrown off a blade, the one thing here so slippery.
            let paint = if material.friction < 0.2 { paint.coloured(ICE) } else { paint };
            // Aluminium, the craft's, in a red that shows against the water.
            let paint = if paint.rgb == Paint::ALUMINIUM { paint.coloured([214, 92, 64]) } else { paint };
            Some((Thing::Body(b), Placed::of(&world.pose(b)?), Look::Solid(world.shape(b)?, paint)))
        })
    });
    let red = Paint { rgb: [214, 92, 64], metal: false };
    let parts = lab.rig.parts().into_iter().enumerate().map(|(i, (size, pose))| {
        let cube = Shape::cuboid(DVec3::ONE);
        (Thing::Part(i), Placed::of(&pose).scaled(size.as_vec3()), Look::Solid(cube, red))
    });
    let white = Paint { rgb: ICE, metal: false };
    let ice = lab.rig.ice().into_iter().enumerate().map(|(i, (size, pose))| {
        let cube = Shape::cuboid(DVec3::ONE);
        (Thing::Ice(i), Placed::of(&pose).scaled(size.as_vec3()), Look::Solid(cube, white))
    });
    let hull = lab.rig.hull();
    let afloat = !hull.is_empty();
    let hull = afloat.then(|| (Thing::Hull, props::stand(&lab.rig), Look::Shell));
    cast.show(bodies.chain(parts).chain(ice).chain(hull), |look, wardrobe| {
        Some(match look {
            Look::Solid(shape, paint) => wardrobe.plain(shape, paint),
            Look::Shell => props::hull(wardrobe),
        })
    });
    if afloat {
        cast.wear(Thing::Hull, props::shell(&lab.rig));
    }
    if let Some((corner, water)) = props::patch(&lab.rig) {
        cast.lay(Thing::Water, laid(corner), water, props::clear);
    }
}

/// Moves the camera along with the craft its bench follows, as far as it went in the beat.
pub(crate) fn follow(mut lab: ResMut<Lab>, mut camera: Query<&mut Flyer>) {
    let now = lab.rig.followed();
    if let (Some(now), Some(before), Ok(mut flyer)) = (now, lab.followed, camera.single_mut()) {
        flyer.carry(now - before);
    }
    lab.followed = now;
}
