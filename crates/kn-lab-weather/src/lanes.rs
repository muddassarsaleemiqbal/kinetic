//! Bench 3's braking lanes, drawn beside the mud plot at a seventh of a map unit a metre so a stop on wet ice shows
//! whole from the camera's height: five strips of road side by side, each the colour of what lies on it, a white bar
//! across them where the brakes go on, and the pickup on each, three times its size to be seen. The pointer on a lane
//! reads its stop.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Paint, Placed};
use kn_stress::traction::bench::car::Reading;
use kn_stress::weather::{Laid, Lanes};
use kn_units::Meters;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Lab units a metre along a lane, and how long a lane is, m: the run up and a stop on wet ice.
const SCALE: f64 = 0.14;
const LONG: f64 = 640.0;
/// A lane's width and how far apart they lie, lab units; how far the first is south of the map's centre, and how far
/// over the relief.
const WIDE: f64 = 3.0;
const APART: f64 = 4.0;
const FIRST: f64 = 14.0;
const RAISE: f64 = 3.0;
/// A pickup, lab units: 5.4 m by 1.9 m and 1.8 m tall, three times its size.
const PICKUP: DVec3 = DVec3::new(3.24, 0.92, 1.02);
/// How high its underside stands over the road, and how many lab units a metre of it is, so that its wheels are its own.
const CLEAR: f64 = 0.18;
const LARGE: f64 = 0.6;

/// Everything of the lanes', taken away with the bench.
#[derive(Component)]
pub(crate) struct Prop;

/// A lane's pickup: its place in the lanes' order.
#[derive(Component)]
pub(crate) struct Pickup(usize);

/// The build and the run the lanes were drawn for.
#[derive(Default)]
pub(crate) struct Drawn(Option<u32>);

/// The west end of lane `n`'s middle, on the road.
fn start(lab: &Lab, n: usize) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let middle = place(lab, half, half, ground(lab, half, half)) + DVec3::Y * RAISE;
    middle + DVec3::new(-0.5 * LONG * SCALE, 0.0, FIRST + APART * real(n))
}

/// What a lane looks like under what lies on it, sRGB.
const fn colour(laid: Laid) -> [f32; 3] {
    match laid {
        Laid::Dry => [0.33, 0.33, 0.34],
        Laid::Rain => [0.16, 0.22, 0.33],
        Laid::Ice => [0.62, 0.76, 0.88],
        Laid::Salted => [0.52, 0.5, 0.46],
        Laid::Thaw => [0.44, 0.6, 0.78],
    }
}

/// Lays the lanes when bench 3 is built, and takes them away with it.
pub(crate) fn build(
    mut commands: Commands,
    lab: Res<Lab>,
    mut drawn: Local<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    props: Query<Entity, With<Prop>>,
) {
    if drawn.0 == Some(lab.build) {
        return;
    }
    drawn.0 = Some(lab.build);
    for entity in &props {
        commands.entity(entity).despawn();
    }
    let Some(lanes) = &lab.lanes else { return };
    let mut block = |size: DVec3, [r, g, b]: [f32; 3]| {
        let material = StandardMaterial { base_color: Color::srgb(r, g, b), unlit: true, ..default() };
        (Mesh3d(meshes.add(Cuboid::from_size(size.as_vec3()))), MeshMaterial3d(materials.add(material)))
    };
    for (n, (laid, _, cars)) in lanes.rows().enumerate() {
        let from = start(&lab, n);
        let long = LONG * SCALE;
        let middle = from + DVec3::X * (0.5 * long);
        commands.spawn((Prop, block(DVec3::new(long, 0.2, WIDE), colour(laid)), Placed::at(middle - DVec3::Y * 0.1)));
        let line = from + DVec3::new(cars.run_up() * SCALE, 0.05, 0.0);
        commands.spawn((Prop, block(DVec3::new(0.3, 0.1, WIDE), [0.95; 3]), Placed::at(line)));
        let at = pickup(from, cars.at());
        commands.spawn((Prop, Pickup(n), block(PICKUP, [0.8, 0.12, 0.08]), Placed::at(at)));
    }
}

/// Where a pickup whose middle is `at` metres along its own road is drawn.
fn pickup(from: DVec3, at: DVec3) -> DVec3 {
    from + DVec3::new(at.x * SCALE, 0.5 * PICKUP.y + CLEAR, at.z * SCALE)
}

/// A pickup's wheel, by its lane and its corner.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Wheel(usize, usize);

/// The pickups' wheels, steered and turned as their solver has them: they stop where the brakes lock them.
pub(crate) fn wheels(lab: Res<Lab>, mut cast: Cast<Wheel>) {
    let mut parts = Vec::new();
    for (n, (_, _, cars)) in lab.lanes.iter().flat_map(Lanes::rows).enumerate() {
        let (middle, over) = (cars.at(), start(&lab, n));
        for (k, (body, [radius, wide])) in cars.wheels().into_iter().enumerate() {
            let (Some(pose), Some((_, rate))) = (cars.world().pose(body), cars.world().velocity(body)) else {
                continue;
            };
            let off = pose.position - middle;
            let on = over
                + DVec3::new(middle.x * SCALE + off.x * LARGE, 0.02 + radius * LARGE, middle.z * SCALE + off.z * LARGE);
            // Its axle is its own z.
            let turned = pose.rotation * DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
            let shape =
                Shape::Cylinder { radius: Meters::new(radius * LARGE), half_length: Meters::new(0.5 * wide * LARGE) };
            parts.push((Wheel(n, k), Placed::at(on).turned(turned).whirling(rate), shape));
        }
    }
    cast.show(parts, |shape, wardrobe| Some(wardrobe.plain(shape, Paint { rgb: [44, 44, 48], metal: false })));
}

/// Moves each pickup to where it is after the beat.
pub(crate) fn show(lab: Res<Lab>, mut pickups: Query<(&Pickup, &mut Placed)>) {
    let Some(lanes) = &lab.lanes else { return };
    let places: Vec<DVec3> = lanes.rows().map(|(.., cars)| cars.at()).collect();
    for (n, mut placed) in &mut pickups {
        if let Some(&at) = places.get(n.0) {
            let to = pickup(start(&lab, n.0), at);
            if placed.position != to {
                placed.position = to;
            }
        }
    }
}

/// How a lane's pickup goes, in words.
pub(crate) fn words(laid: Laid, grip: f64, r: &Reading) -> String {
    let what = if r.over {
        format!("stood {:.1} m on after {:.1} s", r.distance, r.time)
    } else if r.time > 0.0 {
        format!("braking, {:.0} km/h after {:.0} m", r.speed * 3.6, r.distance)
    } else {
        format!("rolling up at {:.0} km/h", r.speed * 3.6)
    };
    let ice = if grip < 1.0 { format!(" (ice {:.0} % of the dry grip)", grip * 100.0) } else { String::new() };
    format!("{}{ice}: {what}", laid.name())
}

/// The reading of the lane under `ray`, on bench 3.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let lanes = lab.lanes.as_ref()?;
    let whole = Shape::cuboid(DVec3::new(LONG * SCALE, 1.4, WIDE));
    let middle = DVec3::new(0.5 * LONG * SCALE, 0.5, 0.0);
    let hit = |n: usize| hit_shape(ray, whole, start(lab, n) + middle, DQuat::IDENTITY);
    let nearest = lanes.rows().enumerate().filter_map(|(n, row)| Some((hit(n)?, row)));
    let (_, (laid, grip, cars)) = nearest.min_by(|a, b| a.0.total_cmp(&b.0))?;
    Some(words(laid, grip, cars.reading()))
}
