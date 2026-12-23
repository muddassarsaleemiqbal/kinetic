//! Bench 3's snowed-up pickups and shed (`weather-precip.md` §2.3), drawn west of the map's southern half at half a map unit a metre, their road running south: the yard, the shed's roof on its posts, the
//! pickups with their wheels, and the snow where it lies, on them or where it fell. The pointer on the yard reads all of it.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Paint, Placed};
use kn_stress::weather::{Morning, Snowed};

use crate::bridge::{SCALE, painted, scaled};
use crate::map::{ground, place, real};
use crate::sim::Lab;

/// How far west and south (north, if negative) of the map's centre the yard's near corner is, and how far over the relief, lab units.
const WEST: f64 = 64.0;
const SOUTH: f64 = -6.0;
const RAISE: f64 = 3.0;
/// The shed's posts, m wide, and how far in from its roof's corners they stand.
const POST: f64 = 0.25;
const IN: f64 = 0.4;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// The yard.
    Yard,
    /// The shed's roof.
    Roof,
    /// Its posts.
    Post(usize),
    /// The carports' roofs and posts, in turn.
    Port(usize),
    /// A pickup's part, in the solver's order.
    Rig(usize),
    /// Snow, in the yard's order.
    Snow(usize),
}

/// The yard's own turn on the map: its road runs south.
fn turn() -> DQuat {
    DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2)
}

/// Where the point `p` of the yard, m, is drawn.
fn at(lab: &Lab, p: DVec3) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    foot + DVec3::new(-WEST, RAISE, SOUTH) + turn() * p * SCALE
}

/// Draws the yard and all in it.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>) {
    let Some(yard) = &lab.snowed else {
        cast.clear();
        return;
    };
    let plain = |rgb: [u8; 3]| Paint { rgb, metal: false };
    let put = |p: DVec3, turned: DQuat| Placed { rotation: turn() * turned, ..Placed::at(at(&lab, p)) };
    let cube = Shape::cuboid(DVec3::ONE);
    let block = |size: DVec3, p: DVec3, turned: DQuat| put(p, turned).scaled((size * SCALE).as_vec3());
    let [long, wide] = Snowed::SIZE;
    let floor = block(DVec3::new(long, 0.4, wide), DVec3::new(0.5 * long, -0.2, 0.5 * wide), DQuat::IDENTITY);
    let mut parts = vec![(Part::Yard, floor, (cube, plain([92, 92, 94])))];
    if let Some((size, pose)) = yard.sheet() {
        parts.push((Part::Roof, block(size, pose.position, pose.rotation), (cube, plain([120, 128, 134]))));
        let corners = [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)];
        for (n, (x, z)) in corners.into_iter().enumerate() {
            let top = pose.transform_point(DVec3::new(x * (0.5 * size.x - IN), -0.5 * size.y, z * (0.5 * size.z - IN)));
            let post = DVec3::new(POST, top.y, POST);
            let middle = DVec3::new(top.x, 0.5 * top.y, top.z);
            parts.push((Part::Post(n), block(post, middle, DQuat::IDENTITY), (cube, plain([112, 82, 54]))));
        }
    }
    for (n, (size, pose)) in yard.ports().into_iter().enumerate() {
        parts.push((Part::Port(n), block(size, pose.position, pose.rotation), (cube, plain([176, 182, 188]))));
    }
    for (n, (seen, shape, pose)) in yard.seen().into_iter().enumerate() {
        parts.push((Part::Rig(n), put(pose.position, pose.rotation), (scaled(shape), painted(seen, false))));
    }
    for (n, lies) in yard.snow().into_iter().enumerate() {
        if let Some((size, pose)) = lies {
            parts.push((Part::Snow(n), block(size, pose.position, pose.rotation), (cube, plain([240, 244, 250]))));
        }
    }
    cast.show(parts, |(shape, paint), wardrobe| -> Option<Dress> { Some(wardrobe.plain(shape, paint)) });
}

/// How the yard gets on, in words.
pub(crate) fn words(yard: &Snowed) -> String {
    let lies = yard.lies();
    let names = [
        "stops gently",
        "brakes hard",
        "left with a warm cab",
        "parked",
        "parked in a carport",
        "shed",
        "carport",
        "swept carport",
    ];
    let read = |(name, lies): (&str, &kn_stress::weather::Lies)| {
        if name == "carport"
            && let Some(down) = yard.down()
        {
            return format!("carport: DOWN after {down:.1} h");
        }
        let blind = (lies.sees < 0.5).then(|| format!(", {:.0} % of the road to be seen", 100.0 * lies.sees));
        let blind = blind.unwrap_or_default();
        if lies.off { format!("{name}: off{blind}") } else { format!("{name}: {:.0} kg{blind}", lies.on.value()) }
    };
    let each: Vec<String> = names.into_iter().zip(&lies).map(read).collect();
    let now = match yard.doing() {
        Morning::Snowing => "it snows",
        Morning::Driving => "they drive off",
        Morning::Thawing => "the day comes",
        Morning::Falling => "the thaw takes the shed's",
        Morning::Over => "over (U snows again)",
    };
    let clock = (21.0 + yard.hours()).rem_euclid(24.0);
    format!("snow on pickups and a shed, {clock:02.0} h, {now}; {}", each.join(", "))
}

/// The reading of the yard under `ray`, on bench 3.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let yard = lab.snowed.as_ref()?;
    let [long, wide] = Snowed::SIZE;
    let whole = Shape::cuboid(DVec3::new(long, 5.0, wide) * SCALE);
    let middle = at(lab, DVec3::new(0.5 * long, 2.5, 0.5 * wide));
    hit_shape(ray, whole, middle, turn())?;
    Some(words(yard))
}
