//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material, Pose, Shape, World};
use kn_shell::camera::{Flyer, crowd};
use kn_shell::draw::flat_mesh;
use kn_shell::{Cast, Paint, Placed};

use kn_stress::damage::{Against, Part, Station};
use kn_units::Meters;

use crate::lens::{self, Lens};
use crate::sim::{Lab, Rig};
use crate::works::{BESIDE, STAND};

/// The largest body framed when a scene opens, m³: the grounds and roads are left out.
const FRAMED: f64 = 2000.0;

/// The least the camera frames, m, and with a fire in view: its flames stand metres high.
const NEAREST: f64 = 5.0;
/// A monster scene wider than this, m, is seen where most of its bodies stand, that far round.
const SPREAD: f64 = 150.0;
const CROWD: f64 = 25.0;
const FIRES: f64 = 11.0;

/// What the bench draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A solver's body.
    Body(BodyId),
    /// A solver's body under a lens, and the step it is painted by.
    Under(BodyId, u8),
    /// A loose part, by its place in the bench's list.
    Part(usize),
    /// A part of the fire yard, by its id.
    Fire(usize),
    /// The floor under a bench that has none of its own.
    Floor,
}

/// A part of the fire yard's colour.
const fn colour(part: Part) -> [u8; 3] {
    match part {
        Part::Diesel => [92, 74, 40],
        Part::Petrol => [176, 150, 88],
        Part::Water => [176, 208, 228],
        Part::Lead => [168, 36, 30],
        Part::Spark => [255, 246, 200],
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
        Part::Grass => [196, 172, 96],
        Part::Soaked => [92, 104, 52],
        Part::Track => [126, 100, 70],
        Part::Trunk => [88, 66, 46],
        Part::Needles => [44, 78, 48],
    }
}

/// The floor under a bench whose world has none: its size and place.
#[derive(Resource, Default)]
pub(crate) struct Floor(Option<(DVec3, Pose)>);

impl Floor {
    /// The one `world`'s things stand on; none where one of them is as wide as all of them together. What hangs or is held 20 m and more under
    /// the rest is a scene's own fixing.
    fn under(world: &World) -> Option<(DVec3, Pose)> {
        let (mut lo, mut hi, mut widest) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN), 0.0_f64);
        for (shape, pose) in world.bodies().filter_map(|b| Some((world.shape(b)?, world.pose(b)?))) {
            if pose.position.y < -20.0 {
                continue;
            }
            let Shape::Box { half_extents: h } = shape else { continue };
            let reach = (pose.rotation * (DVec3::X * h.x)).abs()
                + (pose.rotation * (DVec3::Y * h.y)).abs()
                + (pose.rotation * (DVec3::Z * h.z)).abs();
            (lo, hi) = (lo.min(pose.position - reach), hi.max(pose.position + reach));
            widest = widest.max(reach.x.min(reach.z));
        }
        let (span, middle) = (hi - lo, 0.5 * (lo + hi));
        if span.x < 0.0 || widest > 0.3 * span.x.max(span.z) {
            return None;
        }
        let size = (3.0 * span.x.max(span.z)).max(30.0);
        let at = DVec3::new(middle.x, lo.y - 0.05, middle.z);
        Some((DVec3::new(size, 0.1, size), Pose::at(at)))
    }
}

/// The dented surfaces as last drawn, a body each.
#[derive(Resource, Default)]
pub(crate) struct Skins(Vec<(BodyId, Vec<[DVec3; 3]>)>);

/// Where a bench says to look from, and at what, where its own bodies do not say it: a door whose one body fills the picture, a line of poles that
/// span a hundred metres for the one that is hit, nuts as wide as a hand in a frame three metres high, and a post that is seen from before the car.
fn framed(lab: &Lab) -> Option<(DVec3, DVec3)> {
    let across = |middle: DVec3, size: f64| Some((middle + DVec3::new(0.0, 0.45 * size, 0.9 * size), middle));
    match &lab.rig {
        Rig::Shutter(_) => across(DVec3::new(0.0, 2.0, 0.0), 11.0),
        Rig::Pole(_) => across(DVec3::new(3.0, 3.5, 0.0), 26.0),
        Rig::Machine(machine) if machine.station == Station::Seizing => across(DVec3::new(0.1, 1.5, 0.0), 2.0),
        Rig::Machine(machine) => match machine.station {
            Station::Bend | Station::Press => across(DVec3::new(0.0, 1.7, 0.0), 3.2),
            Station::Bolt | Station::Weld => across(DVec3::new(0.0, 1.5, 0.0), 0.8),
            // The winches' drums stand five metres up, so the span of what moves leaves them off the top of the picture.
            Station::Wound => Some((DVec3::new(8.0, 4.4, 4.2), DVec3::new(0.0, 2.75, 0.0))),
            Station::Skin => across(DVec3::new(0.0, 1.35, 0.0), 3.2),
            Station::Tip => Some((DVec3::new(4.4, 3.2, 5.2), DVec3::new(0.0, 1.4, 0.0))),
            // Beside one another along z: seen from before their ends.
            Station::Alloy | Station::Sections => Some((DVec3::new(4.6, 2.6, 3.0), DVec3::new(0.8, 1.45, 0.0))),
            Station::Unheld => Some((DVec3::new(8.0, 3.6, 5.2), DVec3::new(1.8, 1.5, 0.0))),
            Station::Snapping => Some((DVec3::new(1.7, 2.5, 4.0), DVec3::new(-0.2, 1.15, 0.0))),
            Station::Parting => Some((DVec3::new(1.6, 4.4, 7.4), DVec3::new(1.2, 0.6, 0.0))),
            // Its ram is under its deck, whose underside is seen from the end that goes up.
            Station::Lashed => Some((DVec3::new(6.6, 1.7, 5.0), DVec3::new(0.0, 1.1, 0.0))),
            Station::Rigged => Some((DVec3::new(6.2, 3.0, 4.2), DVec3::new(0.6, 1.25, 0.0))),
            _ => None,
        },
        Rig::Crash(_) if lab.against != Against::Wall => Some((DVec3::new(9.0, 3.6, 5.5), DVec3::new(4.0, 0.9, 0.0))),
        _ => None,
    }
}

/// Frames a scene just built: the camera back and above the box its moving bodies and
/// loose parts span (all of its bodies if none moves; the grounds and roads left out), looking at its middle.
pub(crate) fn frame(
    mut lab: ResMut<Lab>,
    (mut skins, mut floor): (ResMut<Skins>, ResMut<Floor>),
    mut camera: Query<&mut Flyer>,
) {
    let world = lab.rig.world();
    floor.0 = if lab.rig.burning().is_empty() { Floor::under(world) } else { None };
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    let small = world.bodies().filter(|&b| world.shape(b).is_some_and(|s| s.volume().value() < FRAMED));
    let moves = world.bodies().any(|b| world.mass(b).is_some());
    let small = small.filter(|&b| !moves || world.mass(b).is_some()).filter_map(|b| world.pose(b));
    // The meadow is all of what there is to see.
    let field = if let Rig::Meadow(meadow) = &lab.rig { meadow.parts() } else { Vec::new() };
    let field = field.into_iter().map(|p| p.pose);
    // What turns stands before them, bodiless.
    let turns = match &lab.rig {
        Rig::Workshop(_) => vec![STAND - DVec3::X * 2.0, STAND + DVec3::new(2.0, 1.0, 0.0)],
        Rig::Wreck(_) => vec![BESIDE],
        _ => Vec::new(),
    };
    let field = field.chain(turns.into_iter().map(Pose::at));
    let mut seen = Vec::new();
    for pose in small.chain(lab.rig.parts().into_iter().map(|(_, pose)| pose)).chain(field) {
        let p = pose.position;
        (lo, hi) = (lo.min(p), hi.max(p));
        seen.push(p);
    }
    if matches!(lab.rig, Rig::Scene(_))
        && (hi - lo).max_element() > SPREAD
        && let Some(most) = crowd(&seen, CROWD)
    {
        (lo, hi) = (most - DVec3::splat(CROWD), most + DVec3::splat(CROWD));
    }
    if let Rig::Sled(sled) = &lab.rig {
        // Seen where its stop leaves it, not where it is let go.
        let (_, begins, speed) = sled.clock();
        let on = DVec3::X * (speed * (begins + 0.05));
        (lo, hi) = (lo + on, hi + on);
    }
    if let (Some((eye, middle)), Ok(mut flyer)) = (framed(&lab), camera.single_mut()) {
        flyer.aim(eye, middle);
    } else if lo.x <= hi.x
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
pub(crate) fn show(lab: Res<Lab>, floor: Res<Floor>, mut skins: ResMut<Skins>, mut cast: Cast<Thing>) {
    let world = lab.rig.world();
    // Under a lens a body is another thing, by its step: a thing keeps its paint.
    let steps = lab.lens.steps(&lab.rig);
    // Under a lens a beam's own plate is what has its colour.
    let clad = if lab.lens == Lens::Off { lab.rig.clad() } else { Vec::new() };
    let bodies = world.bodies().filter(|b| !clad.contains(b)).filter_map(|b| {
        let at = Placed::of(&lab.rig.drawn(b)?).whirling(world.velocity(b)?.1);
        if lab.lens == Lens::Off {
            return Some((Thing::Body(b), at, (world.shape(b)?, Paint::of(&world.material(b)?))));
        }
        let step = steps.get(&b).copied().filter(|_| world.mass(b).is_some());
        let paint = Paint { rgb: lens::colour(step), metal: false };
        Some((Thing::Under(b, step.unwrap_or(u8::MAX)), at, (world.shape(b)?, paint)))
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
    let floor = floor.0.map(|(size, pose)| {
        let look = (Shape::cuboid(DVec3::ONE), Paint { rgb: [150, 148, 142], metal: false });
        (Thing::Floor, Placed::of(&pose).scaled(size.as_vec3()), look)
    });
    cast.show(bodies.chain(parts).chain(burning).chain(floor), |(shape, paint), wardrobe| {
        Some(wardrobe.plain(shape, paint))
    });
    let worn = core::mem::take(&mut skins.0);
    // A dent is drawn on the body itself, not on what stands for it under a lens.
    if lab.lens != Lens::Off {
        return;
    }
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
