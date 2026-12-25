//! Point and read: the ground's cell or the body under the pointer, and what the solver has there.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Shape};
use kn_shell::tip::{Pointer, hit_shape};
use kn_stress::terrain::Site;
use kn_terrain_world::{CellPos, PatchKey, UNIT, World as Ground};
use kn_units::Meters;

use crate::ground::top_soil;
use crate::sim::Lab;

/// How far the ground is looked for, m, and the steps it is looked for in: under a cell's width.
const FAR: f64 = 400.0;
const STEP: f64 = 0.1;

/// Finds what is under the pointer and shows its reading.
pub(crate) fn read(mut lab: ResMut<Lab>, mut pointer: Pointer) {
    let ray = pointer.ray();
    let reading = ray.and_then(|ray| reading(&lab.site, ray));
    lab.at = ray.and_then(|ray| met(lab.site.terrain().world(), ray)).map(|(_, cell)| cell);
    pointer.say(reading);
}

/// What is nearest along the ray, and its values.
pub(crate) fn reading(site: &Site, ray: (DVec3, DVec3)) -> Option<String> {
    let world = &site.world;
    let hits = world.bodies().filter_map(|b| {
        let (shape, pose) = (world.shape(b)?, world.pose(b)?);
        let at = hit_shape(ray, shape, pose.position, pose.rotation)?;
        (at > 0.0 && shape.volume().value() < 1e6).then_some((at, b, shape))
    });
    let body = hits.min_by(|a, b| a.0.total_cmp(&b.0));
    let ground = site.terrain().world();
    let cell = met(ground, ray);
    match (body, cell) {
        (Some((at, b, shape)), found) if found.is_none_or(|(there, _)| at < there) => self::body(site, b, shape),
        (_, Some((_, cell))) => Some(soil(ground, cell)),
        _ => None,
    }
}

/// Where the ray first goes under the ground, m along it, and the cell it does so in.
fn met(ground: &Ground, (origin, dir): (DVec3, DVec3)) -> Option<(f64, CellPos)> {
    let under = |t: f64| {
        let p = origin + dir * t;
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        (p.y <= ground.surface(cell)).then_some((t, cell))
    };
    core::iter::successors(Some(0.0), |t| Some(t + STEP)).take_while(|t| *t < FAR).find_map(under)
}

/// A cell's soil: what lies at its top, where it stands and what has been done to it.
fn soil(ground: &Ground, cell: CellPos) -> String {
    let units = |n: i64| f64::from(i32::try_from(n).unwrap_or(i32::MAX)) * UNIT.value();
    let (surface, solid) = (ground.surface(cell), ground.solid_units(cell));
    let name = top_soil(ground, cell).map_or_else(|| "bedrock".to_owned(), |k| k.name().to_owned());
    let mut out = format!("{name}, {surface:.3} m high");
    let (gone, loose) = (units(ground.original_units(cell) - solid), surface - units(solid));
    if gone.abs() > 5e-4 {
        out += &format!(
            "\n{:.1} cm {} the bank",
            100.0 * gone.abs(),
            if gone > 0.0 { "pressed or cut out of" } else { "over" }
        );
    }
    if loose > 5e-4 {
        out += &format!("\n{:.1} cm of loose soil on it", 100.0 * loose);
    }
    out += &format!("\n{:.0} % of its pores wet", f64::from(ground.moisture(cell)) / 2.55);
    let pressed = ground.preconsolidation(cell).value();
    if pressed > 1.0 {
        out += &format!("\nremembers {:.0} kPa", pressed / 1e3);
    }
    if let Some(patch) = ground.patch(PatchKey::of(cell)) {
        let (water, snow) = (patch.puddle_nm(cell).unwrap_or(0), patch.snow_mm(cell).unwrap_or(0));
        if water > 10_000 {
            out += &format!("\n{:.1} mm of water on it", f64::from(water) * 1e-6);
        }
        if snow > 0 {
            out += &format!("\n{snow} mm of snow on it");
        }
    }
    out
}

/// A body: its size and mass, how fast it goes, and what the ground and its rig push it with.
fn body(site: &Site, b: BodyId, shape: Shape) -> Option<String> {
    let world = &site.world;
    let mass = world.mass(b)?.mass.value();
    let size = match shape {
        Shape::Box { half_extents: h } | Shape::RoundBox { half_extents: h, .. } => {
            format!("{:.2} x {:.2} x {:.2} m", 2.0 * h.x, 2.0 * h.y, 2.0 * h.z)
        }
        Shape::Sphere { radius } => format!("a ball {:.2} m across", 2.0 * radius.value()),
        Shape::Capsule { half_length, radius } | Shape::Cylinder { half_length, radius } => {
            format!("{:.2} m across, {:.2} m long", 2.0 * radius.value(), 2.0 * half_length.value())
        }
        Shape::Wedge { half_extents: h, taper } => format!(
            "a wedge {:.2} m wide narrowing to {:.2}, {:.2} tall, {:.2} deep",
            2.0 * h.x,
            2.0 * (h.x - taper.value()),
            2.0 * h.y,
            2.0 * h.z
        ),
    };
    let speed = world.velocity(b)?.0.length();
    let push: DVec3 = world.row_pushes().filter(|p| p.body == b).map(|p| p.force).sum();
    let mut out = format!("{size}, {mass:.0} kg\n{speed:.2} m/s");
    if push.length() > 1.0 {
        out += &format!("\npushed {:.1} kN up, {:.1} kN along", push.y / 1e3, libm::hypot(push.x, push.z) / 1e3);
    }
    Some(out)
}
