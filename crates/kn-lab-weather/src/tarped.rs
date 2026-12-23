//! Bench 4's load under a tarpaulin, east of the diesels and three lab units a metre: its cloth where its solver has it, cell by cell, its ropes while they hold, and the load it bares.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_couple_weather::fabric::Sheet;
use kn_couple_weather::tarp::LOAD;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::{Cast, Dress, Paint, Placed};
use kn_stress::weather::tarped::Tarped;
use kn_units::Meters;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Where it stands from the map's centre, lab units, and how many of them a metre is.
const STANDS: DVec3 = DVec3::new(34.0, 3.0, 42.0);
const SCALE: f64 = 3.0;
/// How thick the cloth is drawn, and a rope, m.
const THICK: f64 = 0.016;
const ROPE: f64 = 0.012;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Drawn {
    /// The load, and the bed it stands on.
    Load,
    Bed,
    /// The cloth.
    Cloth,
    /// A rope, by its number.
    Rope(usize),
}

/// Where its foot is.
fn foot(lab: &Lab) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    place(lab, half, half, ground(lab, half, half)) + STANDS
}

/// How far a triangle may face from its corner's mean and still be lit by it, as a cosine: folded sharper, it is a crease and is lit by its own face.
const CREASE: f64 = 0.5;

/// The cloth's two faces, each corner lit by the way the cells about it face, and a crease by its own.
fn mesh(sheet: &Sheet) -> Mesh {
    let at = sheet.at();
    let mut faces = vec![DVec3::ZERO; at.len()];
    let cells: Vec<[usize; 4]> = sheet
        .cells()
        .map(|cell| {
            for k in cell.corners {
                if let Some(f) = faces.get_mut(k) {
                    *f += cell.face;
                }
            }
            cell.corners
        })
        .collect();
    let many = 12 * cells.len();
    let (mut points, mut normals) = (Vec::with_capacity(many), Vec::with_capacity(many));
    for [a, b, c, d] in cells {
        // A cell's `face` is `(d − b) × (c − a)`: seen from its side the corners go round `a, d, c, b`.
        for (side, tris) in [(1.0, [[a, d, c], [a, c, b]]), (-1.0, [[a, c, d], [a, b, c]])] {
            for tri in tris {
                let corner = |k: usize| {
                    let out = side * faces.get(k).copied().unwrap_or(DVec3::Y).normalize_or(DVec3::Y);
                    Some((*at.get(k)? + 0.5 * THICK * out, out))
                };
                let [Some(p), Some(q), Some(r)] = tri.map(corner) else { continue };
                let own = (q.0 - p.0).cross(r.0 - p.0).normalize_or(p.1);
                for (place, out) in [p, q, r] {
                    points.push((place * SCALE).as_vec3().to_array());
                    normals.push(if out.dot(own) < CREASE { own } else { out }.as_vec3().to_array());
                }
            }
        }
    }
    let count = u32::try_from(points.len()).unwrap_or(0);
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, points)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
        .with_inserted_indices(Indices::U32((0..count).collect()))
}

/// Draws it where it is now.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Drawn>) {
    let mut bodies = Vec::new();
    let paint = |rgb: [u8; 3]| Paint { rgb, metal: false };
    if let Some(tarped) = &lab.tarped {
        let foot = foot(&lab);
        let (long, wide, tall, _) = LOAD;
        let block = |up: f64, size: DVec3| (Placed::at(foot + DVec3::Y * up * SCALE), Shape::cuboid(size * SCALE));
        // A hand inside the cloth, whose cells cut its corners.
        let load = block(0.5 * tall, DVec3::new(2.0 * long - 0.26, tall - 0.12, 2.0 * wide - 0.26));
        let bed = block(-0.1, DVec3::new(2.0 * long + 0.5, 0.16, 2.0 * wide + 0.3));
        bodies.push((Drawn::Load, load.0, (load.1, paint([176, 134, 86]))));
        bodies.push((Drawn::Bed, bed.0, (bed.1, paint([84, 86, 92]))));
        bodies.push((Drawn::Cloth, Placed::at(foot), (Shape::cuboid(DVec3::ONE), paint([38, 92, 150]))));
        let sheet = &tarped.tarp().sheet;
        for (k, tie) in tarped.tarp().ties.iter().enumerate().filter(|(_, t)| t.holds) {
            let Some(eyelet) = sheet.at().get(tie.corner) else { continue };
            let way = *eyelet - tie.hook;
            let turned = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
            let place = Placed::at(foot + (tie.hook + 0.5 * way) * SCALE).turned(turned);
            let shape = Shape::Cylinder { half_length: Meters::new(0.5), radius: Meters::new(ROPE * SCALE) };
            let length = DVec3::new(way.length() * SCALE, 1.0, 1.0);
            bodies.push((Drawn::Rope(k), place.scaled(length.as_vec3()), (shape, paint([228, 222, 200]))));
        }
    }
    cast.show(bodies, |(shape, paint), wardrobe| -> Option<Dress> { Some(wardrobe.plain(shape, paint)) });
    if let Some(tarped) = &lab.tarped {
        cast.wear(Drawn::Cloth, mesh(&tarped.tarp().sheet));
    }
}

/// How it does, in words.
pub(crate) fn words(t: &Tarped) -> String {
    let r = t.reading();
    let (held, of) = r.ropes;
    let (now, most) = r.pulls;
    let how = t.how().name();
    if r.gone {
        return format!("N another sheet; load under a tarpaulin, {how}: BLOWN AWAY at {:.0} m/s", r.wind.value());
    }
    let torn = if r.torn > 0.0 { format!(", TORN over {:.1} m", r.torn) } else { String::new() };
    let lost = if held < of { format!(", {} eyelets PULLED OUT", of - held) } else { String::new() };
    format!(
        "N another sheet; load under a tarpaulin, {how}: wind {:.0} m/s and rising, {held} ropes, the hardest pull {:.0} N, {:.0} at the most{lost}{torn}",
        r.wind.value(),
        now.value(),
        most.value()
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_stress::weather::tarped::How;

    /// Each of its faces is lit from the side it is seen from: its corners go round against the clock about the way each is lit, crumpled too.
    #[test]
    fn its_faces_look_out() {
        for (how, beats) in [(How::New, 60), (How::Old, 60 * 46)] {
            let mut t = Tarped::new(how);
            (0..beats).for_each(|_| t.beat());
            let mesh = mesh(&t.tarp().sheet);
            let read = |of| mesh.attribute(of).and_then(|a| a.as_float3()).unwrap().to_vec();
            let (points, normals) = (read(Mesh::ATTRIBUTE_POSITION), read(Mesh::ATTRIBUTE_NORMAL));
            for (at, lit) in points.chunks(3).zip(normals.chunks(3)) {
                let [a, b, c] = [0, 1, 2].map(|k| Vec3::from(at[k]));
                let own = (b - a).cross(c - a);
                assert!(lit.iter().all(|n| own.dot(Vec3::from(*n)) >= 0.0), "{a} {b} {c}");
            }
        }
    }
}
