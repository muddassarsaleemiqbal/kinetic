//! How the bench's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material, Part, Pose, Shape, World};
use kn_shell::beat::seen;
use kn_shell::camera::Flyer;
use kn_shell::draw::f32_of;
use kn_shell::{Cast, Haze, Paint, Placed, line};
use kn_stress::air_water::{Seen, Sweep};
use kn_stress::seen::Roll;
use kn_units::Meters;

use crate::props;
use crate::rig::Rig;
use crate::scenery::laid;
use crate::sim::Lab;

/// What a bench draws that moves or changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A solver's body.
    Body(BodyId),
    /// One of the shapes a body is made of.
    Piece(BodyId, usize),
    /// A loose part, by its place in the bench's list.
    Part(usize),
    /// A log of the driftwood, by its number.
    Log(usize),
    /// A piece of a rope, by the rope and its own place along it.
    Rope(usize, usize),
    /// The ice on a blade, by its place in the bench's list.
    Ice(usize),
    /// A blade of a rotor.
    Blade(usize, usize),
    /// The disc a rotor's blades sweep, and whether they have ice on.
    Disc(usize, bool),
    /// A rudder, by its place among the craft's.
    Plate(usize),
    /// A wheel, by its place among the craft's.
    Wheel(usize),
    /// A piece of an instrument, by its place among them.
    Gyro(usize),
    /// The bench's hull, drawn from its own shell.
    Hull,
    /// The sand under it.
    Sand,
    /// The bench's water.
    Water,
}

/// Ice's colour.
const ICE: [u8; 3] = [236, 244, 250];

/// The craft's, which shows against the water.
const RED: Paint = Paint { rgb: [214, 92, 64], metal: false };
/// Wet sand and gravel.
const EARTH: Paint = Paint { rgb: [176, 128, 78], metal: false };
/// How thick a rope is drawn, m: a deck crane's hoist rope.
const ROPE: f64 = 0.03;
/// How many times more a rotor's disc covers of what is behind it than its blades do, so that it shows.
const SHOWS: f32 = 6.0;

/// What a thing is drawn from.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Look {
    Solid(Shape, Paint),
    /// A disc that lets this share of what is behind it be covered, and its colour.
    Disc(f32, [u8; 3]),
    Shell,
}

/// Frames a bench just built: the bench's own view, or for a scene the camera back and above the box its bodies span
/// (anything over 100 m across left out), looking at its middle. A bench whose act stands another model up is drawn
/// afresh, and the camera stays where it was flown to, or by the craft it goes along with.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut cast: Cast<Thing>, mut camera: Query<&mut Flyer>) {
    cast.clear();
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    if let Some(world) = lab.rig.world() {
        let small = world.bodies().filter(|b| world.shape(*b).is_some_and(|s| s.volume().value() < 1e6));
        for pose in small.filter_map(|b| world.pose(b)) {
            (lo, hi) = (lo.min(pose.position), hi.max(pose.position));
        }
    }
    if lab.laid {
        if let Ok(mut flyer) = camera.single_mut() {
            stay_by(&mut lab, &mut flyer);
        }
    } else if let Ok(mut flyer) = camera.single_mut() {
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

/// Puts the camera by the craft it goes along with, where that was put elsewhere, as it was by it before.
pub(crate) fn stay_by(lab: &mut Lab, flyer: &mut Flyer) {
    let now = lab.rig.followed();
    if let (Some(now), Some(before)) = (now, lab.followed) {
        flyer.jump(now - before);
    }
    lab.followed = now;
}

/// A rotor as an eye sees it: its blades while they turn slowly, narrower as they go faster, and in their place the disc they
/// sweep, which would otherwise be blades that jump a third of a circle from one picture to the next.
fn rotor(n: usize, sweep: &Sweep, iced: bool, speed: f64) -> Vec<(Thing, Placed, Look)> {
    let share = seen(sweep.rate, speed);
    let rate = sweep.disc.rotation * DVec3::X * sweep.rate;
    let mut out = Vec::new();
    if share > 0.0 {
        out.extend(sweep.blades.iter().enumerate().map(|(b, (size, pose))| {
            let size = size.as_vec3() * Vec3::new(1.0, share, 1.0);
            (
                Thing::Blade(n, b),
                Placed::of(pose).whirling_about(rate, sweep.disc.position).scaled(size),
                Look::Solid(Shape::cuboid(DVec3::ONE), RED),
            )
        }));
    }
    if share < 1.0 {
        let wide = 2.0 * f32_of(sweep.radius) * (1.0 - share);
        let rgb = if iced { ICE } else { RED.rgb };
        let look = Look::Disc((SHOWS * f32_of(sweep.covers)).min(0.5), rgb);
        out.push((Thing::Disc(n, iced), Placed::of(&sweep.disc).scaled(Vec3::new(0.01, wide, wide)), look));
    }
    out
}

/// A body in `paint`: its shape, or each of those it is made of.
fn solid(world: &World, body: BodyId, paint: Paint) -> Vec<(Thing, Placed, Look)> {
    let (Some(pose), Some(shape), Some((_, rate))) = (world.pose(body), world.shape(body), world.velocity(body)) else {
        return Vec::new();
    };
    let Some(parts) = world.parts(body) else {
        return vec![(Thing::Body(body), Placed::of(&pose).whirling(rate), Look::Solid(shape, paint))];
    };
    let piece = |(i, p): (usize, &Part)| {
        let placed = Placed::of(&pose.compose(&Pose::new(p.at, p.turn))).whirling_about(rate, pose.position);
        (Thing::Piece(body, i), placed, Look::Solid(p.shape, paint))
    };
    parts.list().iter().enumerate().map(piece).collect()
}

/// Draws the bench's bodies, its loose parts as boxes, its hull and its water, where it has them.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Thing>) {
    let bodies = lab.rig.world().into_iter().flat_map(|world| {
        world.bodies().filter(|b| !lab.rig.shelled(*b)).filter_map(move |b| {
            let material = world.material(b)?;
            let paint = Paint::of(&material);
            // Ice thrown off a blade, the one thing here so slippery.
            let paint = if material.friction < 0.2 { paint.coloured(ICE) } else { paint };
            // Aluminium, the craft's, in a red that shows against the water.
            let paint = if paint.rgb == Paint::ALUMINIUM { paint.coloured([214, 92, 64]) } else { paint };
            Some(solid(world, b, paint))
        })
    });
    let bodies = bodies.flatten();
    // A river's bed is its own colour.
    let made = if matches!(lab.rig, Rig::Washout(_)) { EARTH } else { RED };
    let parts = lab.rig.parts().into_iter().enumerate().map(|(i, (size, pose))| {
        let cube = Shape::cuboid(DVec3::ONE);
        (Thing::Part(i), Placed::of(&pose).scaled(size.as_vec3()), Look::Solid(cube, made))
    });
    let wood = Paint::of(&Material::WOOD);
    let drift = lab.rig.drift().into_iter().enumerate();
    let drift = drift.map(|(i, (shape, pose))| (Thing::Log(i), Placed::of(&pose), Look::Solid(shape, wood)));
    let ropes = lab.rig.world().into_iter().flat_map(|world| world.ropes().map(|r| world.rope_curve(r)));
    let ropes = ropes.enumerate().flat_map(|(n, points)| {
        let pieces = line::pieces(&points, ROPE).into_iter().enumerate();
        pieces.map(move |(k, (at, shape))| (Thing::Rope(n, k), at, Look::Solid(shape, line::WIRE)))
    });
    let speed = clock.relative_speed_f64();
    let Seen { sweeps, plates, wheels } = lab.rig.seen();
    let white = Paint { rgb: ICE, metal: false };
    // The blades' ice is seen once they are slow enough to be; a lake's always.
    let ice =
        if sweeps.is_empty() || sweeps.iter().any(|s| seen(s.rate, speed) >= 1.0) { lab.rig.ice() } else { Vec::new() };
    let iced = !lab.rig.ice().is_empty();
    let rotors = sweeps.iter().enumerate().flat_map(|(n, sweep)| rotor(n, sweep, iced, speed));
    let ice = ice.into_iter().enumerate().map(|(i, (size, pose))| {
        let cube = Shape::cuboid(DVec3::ONE);
        (Thing::Ice(i), Placed::of(&pose).scaled(size.as_vec3()), Look::Solid(cube, white))
    });
    let plates = plates.into_iter().enumerate().map(|(i, (size, pose))| {
        let cube = Shape::cuboid(DVec3::ONE);
        (Thing::Plate(i), Placed::of(&pose).scaled(size.as_vec3()), Look::Solid(cube, RED))
    });
    let wheels = wheels.into_iter().enumerate().map(|(i, Roll { size: [radius, width], place, spin })| {
        let tyre = Shape::Cylinder { radius: Meters::new(radius), half_length: Meters::new(0.5 * width) };
        (Thing::Wheel(i), Placed::of(&place).whirling(spin), Look::Solid(tyre, Paint::of(&Material::RUBBER)))
    });
    let gyro = match &lab.rig {
        Rig::Blind(rig) => crate::gyro::horizon(rig, speed),
        Rig::Firth(rig) => crate::chart::pieces(rig, speed),
        Rig::Fireboat(rig) => crate::chart::streaks(rig.water(), speed),
        Rig::Plane(rig) => crate::chart::streaks(rig.spray(), speed),
        Rig::Climb(rig) => crate::gyro::needle(rig, speed),
        Rig::Heaving(rig) => crate::windlass::pieces(rig, speed),
        _ => Vec::new(),
    };
    let gyro = gyro.into_iter().enumerate().map(|(i, b)| (Thing::Gyro(i), b.at, Look::Solid(b.shape, b.paint)));
    let hull = lab.rig.hull();
    let afloat = !hull.is_empty();
    let hull = afloat.then(|| (Thing::Hull, props::stand(&lab.rig), Look::Shell));
    let things = bodies
        .chain(parts)
        .chain(drift)
        .chain(ropes)
        .chain(rotors)
        .chain(ice)
        .chain(plates)
        .chain(wheels)
        .chain(gyro)
        .chain(hull);
    cast.show(things, |look, wardrobe| {
        Some(match look {
            Look::Solid(shape, paint) => wardrobe.plain(shape, paint),
            Look::Disc(covers, rgb) => props::disc(wardrobe, covers, rgb),
            Look::Shell => props::hull(wardrobe),
        })
    });
    if afloat {
        cast.wear(Thing::Hull, props::shell(&lab.rig));
    }
    if let Some((corner, sand)) = props::sand(&lab.rig) {
        cast.lay(Thing::Sand, laid(corner), sand, props::earth);
    }
    if let Some((corner, water)) = props::patch(&lab.rig) {
        cast.lay(Thing::Water, laid(corner), water, props::clear);
    }
}

/// Draws the dust in the bench's air.
pub(crate) fn dust(lab: Res<Lab>, mut haze: ResMut<Haze>) {
    haze.show(lab.rig.dust());
}

/// Moves the camera along with the craft its bench follows, as far as it went in the beat.
pub(crate) fn follow(mut lab: ResMut<Lab>, mut camera: Query<&mut Flyer>) {
    let now = lab.rig.followed();
    if let (Some(now), Some(before), Ok(mut flyer)) = (now, lab.followed, camera.single_mut()) {
        flyer.carry(now - before);
    }
    lab.followed = now;
}
