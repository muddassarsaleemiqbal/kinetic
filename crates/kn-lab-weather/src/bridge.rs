//! Bench 3's road with a bridge in it, twice: bare, and gritted in the night. Drawn south of the ploughed field at half a map unit a
//! metre: the road and the deck grey where they are clear, dark where they are wet and white by their ice, a cutting under the
//! deck, a white bar where the pickup's brakes go on, and the vehicles with their wheels and the gritter's disc
//! turning as the solver has them. The pointer on a road reads it.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Paint, Placed};
use kn_stress::weather::{Bridge, Crossing, Seen};
use kn_units::Meters;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Lab units a metre, how far south of the map's centre the first road lies, how far apart the two are, and how far over
/// the relief.
pub(crate) const SCALE: f64 = 0.5;
const SOUTH: f64 = 56.0;
const APART: f64 = 7.0;
const RAISE: f64 = 3.0;
/// How deep the ground is drawn beside the cutting, and how thick the deck, m.
const DEEP: f64 = 5.0;
const THICK: f64 = 0.3;

/// What is drawn of a road, by which of the two it is.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// The road up to the bridge and past it, its deck, the cutting's floor and the brakes' bar.
    Laid(usize, Piece),
    /// A part of a vehicle, in the solver's order.
    Rig(usize, usize),
}

/// A piece of the road.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Piece {
    Near,
    Far,
    Deck,
    Floor,
    Bar,
}

/// Where the point `p` of road `n`, m, is drawn.
fn at(lab: &Lab, n: usize, p: DVec3) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    foot + DVec3::new((p.x - 0.5 * Bridge::LONG) * SCALE, RAISE + p.y * SCALE, SOUTH + APART * real(n) + p.z * SCALE)
}

/// A shape at the drawing's scale.
pub(crate) fn scaled(shape: Shape) -> Shape {
    let by = |x: Meters| x * SCALE;
    match shape {
        Shape::Box { half_extents } => Shape::Box { half_extents: half_extents * SCALE },
        Shape::Sphere { radius } => Shape::Sphere { radius: by(radius) },
        Shape::Capsule { half_length, radius } => Shape::Capsule { half_length: by(half_length), radius: by(radius) },
        Shape::RoundBox { half_extents, radius } => {
            Shape::RoundBox { half_extents: half_extents * SCALE, radius: by(radius) }
        }
        Shape::Cylinder { half_length, radius } => Shape::Cylinder { half_length: by(half_length), radius: by(radius) },
        Shape::Wedge { half_extents, taper } => Shape::Wedge { half_extents: half_extents * SCALE, taper: by(taper) },
    }
}

/// Asphalt's colour under so much water and ice, by their shares: darker wet, whitened by ice.
fn asphalt([wet, iced]: [f64; 2]) -> Paint {
    // In twelfths, so that a road asks for few paints.
    let step = |x: f64| (x.clamp(0.0, 1.0) * 12.0).round() / 12.0;
    let (wet, iced) = (step(wet), step(iced));
    let mix = |dry: f64, damp: f64, ice: f64| {
        let bare = dry + (damp - dry) * wet;
        kn_shell::draw::f32_of(bare + (ice - bare) * iced)
    };
    Paint { rgb: [mix(92.0, 44.0, 214.0), mix(92.0, 50.0, 230.0), mix(94.0, 66.0, 242.0)].map(byte), metal: false }
}

/// A colour's part as a byte.
fn byte(x: f32) -> u8 {
    (0..=u8::MAX).rfind(|&n| f32::from(n) <= x).unwrap_or(0)
}

/// The pieces of a road: each where it lies, m, its shape and its paint.
fn pieces(road: &Bridge) -> [(Piece, DVec3, Shape, Paint); 5] {
    let [from, to] = Bridge::DECK;
    let slab = |x: [f64; 2], y: [f64; 2]| {
        let size = DVec3::new(x[1] - x[0], y[1] - y[0], Bridge::WIDE);
        (DVec3::new(0.5 * (x[0] + x[1]), 0.5 * (y[0] + y[1]), 0.5 * Bridge::WIDE), Shape::cuboid(size))
    };
    let (land, deck) = (asphalt(road.shares()), asphalt(road.deck()));
    let earth = Paint { rgb: [104, 88, 66], metal: false };
    let (near, far) = (slab([0.0, from], [-DEEP, 0.0]), slab([to, Bridge::LONG], [-DEEP, 0.0]));
    let (span, floor) = (slab([from, to], [-THICK, 0.0]), slab([from, to], [-DEEP, 0.4 - DEEP]));
    // Sunk into the road and short of its sides, so that no face of it lies in one of the road's.
    let sunk = DVec3::new(0.6, 0.25, Bridge::WIDE - 0.6);
    let bar = (DVec3::new(Bridge::BRAKES, -0.075, 0.5 * Bridge::WIDE), Shape::cuboid(sunk));
    [
        (Piece::Near, near.0, near.1, land),
        (Piece::Far, far.0, far.1, land),
        (Piece::Deck, span.0, span.1, deck),
        (Piece::Floor, floor.0, floor.1, earth),
        (Piece::Bar, bar.0, bar.1, Paint { rgb: [240, 240, 240], metal: false }),
    ]
}

/// A vehicle's part's paint: the first of a gritted road's is the gritter's yellow.
pub(crate) fn painted(seen: Seen, gritter: bool) -> Paint {
    let rgb = match seen {
        Seen::Body if gritter => [236, 176, 20],
        Seen::Body => [196, 34, 24],
        Seen::Cab => [70, 84, 100],
        Seen::Wheel => [30, 30, 32],
        Seen::Hopper => [225, 225, 218],
        Seen::Disc => Paint::ALUMINIUM,
    };
    Paint { rgb, metal: matches!(seen, Seen::Disc) }
}

/// Draws the two roads and what goes on them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>) {
    let mut bodies = Vec::new();
    let mut paints = Vec::new();
    for (n, road) in lab.bridges.iter().enumerate() {
        for (piece, middle, shape, paint) in pieces(road) {
            bodies.push((Part::Laid(n, piece), Placed::at(at(&lab, n, middle)), (scaled(shape), paint)));
            paints.push((Part::Laid(n, piece), paint));
        }
        let mut rig = 0_usize;
        for (k, (seen, shape, pose)) in road.seen().into_iter().enumerate() {
            rig += usize::from(seen == Seen::Body);
            let placed = Placed { rotation: pose.rotation, ..Placed::at(at(&lab, n, pose.position)) };
            bodies.push((Part::Rig(n, k), placed, (scaled(shape), painted(seen, road.hopper().is_some() && rig == 1))));
        }
    }
    cast.show(bodies, |(shape, paint), wardrobe| -> Option<Dress> { Some(wardrobe.plain(shape, paint)) });
    for (part, paint) in paints {
        cast.paint(part, paint);
    }
}

/// How a road gets on, in words.
pub(crate) fn words(road: &Bridge) -> String {
    let [wet, iced] = road.deck().map(|s| s * 100.0);
    let celsius = road.surface().map_or(f64::NAN, |(t, _)| t.to_celsius());
    let clock = (12.0 + road.hours()).rem_euclid(24.0);
    let time = format!("{:02.0}:{:02.0}", clock.floor(), (clock.fract() * 60.0).floor());
    let what = match (road.doing(), road.run()) {
        (Crossing::Gritting, Some(run)) => {
            format!("the gritter goes over it at {:.0} km/h, 20 g/m² over 6 m", run.speed * 3.6)
        }
        (Crossing::Driving, Some(run)) => {
            let does = if run.at[0] < Bridge::BRAKES { "comes" } else { "brakes" };
            format!("a pickup {does} at {:.0} km/h", run.speed * 3.6)
        }
        (Crossing::Stood, Some(run)) => format!("the pickup stood {:.1} m past its brakes", run.at[0] - Bridge::BRAKES),
        _ => "the night passes".to_owned(),
    };
    let name = if road.hopper().is_some() { "bridge road, gritted" } else { "bridge road, bare" };
    format!("{name}, {time}: road {celsius:.1} °C, deck {wet:.0} % wet and {iced:.0} % iced; {what}")
}

/// The reading of the road under `ray`, on bench 3.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let whole = Shape::cuboid(DVec3::new(Bridge::LONG, 2.0, Bridge::WIDE) * SCALE);
    let middle = DVec3::new(0.5 * Bridge::LONG, 1.0, 0.5 * Bridge::WIDE);
    let hit = |n: usize| hit_shape(ray, whole, at(lab, n, middle), DQuat::IDENTITY);
    let nearest = lab.bridges.iter().enumerate().filter_map(|(n, road)| Some((hit(n)?, road)));
    nearest.min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, road)| words(road))
}
