//! Bench 2's power line, drawn south of the yard at two fifths of a map unit a metre: a 100 m span between two poles, its
//! sag drawn four times over and the ice on it eight, whitening as it grows, and on the ground once it has parted. The
//! pointer on it reads it.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::draw::f32_of;
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_stress::weather::Hangs;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Lab units a metre along the span and up its poles, how far south of the map's centre it runs and how far over the
/// relief it stands.
const SCALE: f64 = 0.4;
const SOUTH: f64 = 26.0;
const RAISE: f64 = 3.0;
/// The poles' height, m, and how many times over the sag and the ice are drawn.
const POLE: f64 = 10.0;
const SAGS: f64 = 4.0;
const THICK: f64 = 8.0;
/// Pieces the wire is drawn in, and its bare width, lab units.
const PIECES: u32 = 24;
const BARE: f64 = 0.12;
/// The ice at which the wire is drawn white, m.
const WHITE: f64 = 0.01;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// A pole, west or east.
    Pole(bool),
    /// A piece of the wire, and the tenth of white it has.
    Wire(u32, u8),
}

/// Where the point `along` the span from its middle and `up` over the ground is drawn, both in metres.
fn at(lab: &Lab, along: f64, up: f64) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    place(lab, half, half, ground(lab, half, half)) + DVec3::new(along * SCALE, RAISE + up * SCALE, SOUTH)
}

/// The wire's height at `share` of the way along it, m as drawn.
fn hangs(line: &Hangs, share: f64) -> f64 {
    let bow = 4.0 * share * (1.0 - share);
    let drop = if line.span.down { 4.0 * bow * POLE } else { bow * line.sag.value() * SAGS };
    (POLE - drop).max(0.0)
}

/// Draws the poles and the wire as it hangs.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>) {
    let mut parts = Vec::new();
    if let Some(line) = lab.storm.yard().map(kn_stress::weather::Yard::line) {
        let length = line.span.length.value();
        for east in [false, true] {
            let along = if east { 0.5 * length } else { -0.5 * length };
            let size = DVec3::new(0.3, (POLE + 0.6) * SCALE, 0.3).as_vec3();
            parts.push((Part::Pole(east), Placed::at(at(&lab, along, 0.5 * POLE)).scaled(size), ()));
        }
        let wide = BARE + 2.0 * line.span.glaze.value() * SCALE * THICK;
        let white = tenth(line.span.glaze.value() / WHITE);
        for k in 0..PIECES {
            let end = |k: u32| {
                let share = f64::from(k) / f64::from(PIECES);
                at(&lab, (share - 0.5) * length, hangs(&line, share))
            };
            let (from, to) = (end(k), end(k + 1));
            let turn = DQuat::from_rotation_arc(DVec3::X, (to - from).normalize_or(DVec3::X));
            let place = Placed { rotation: turn, ..Placed::at((from + to) * 0.5) };
            let size = DVec3::new((to - from).length(), wide, wide).as_vec3();
            parts.push((Part::Wire(k, white), place.scaled(size), ()));
        }
    }
    cast.show(parts.into_iter().map(|(part, place, ())| (part, place, part)), |part, wardrobe| {
        let colour = match part {
            Part::Pole(_) => Color::srgb(0.42, 0.3, 0.2),
            Part::Wire(_, white) => {
                let w = f32::from(white) / 10.0;
                Color::srgb(0.1 + 0.85 * w, 0.1 + 0.87 * w, 0.12 + 0.88 * w)
            }
        };
        let material = StandardMaterial { base_color: colour, unlit: true, ..default() };
        let mesh = wardrobe.meshes.add(Cuboid::from_length(1.0));
        Some(Dress { mesh, paint: wardrobe.materials.add(material), mark: None, leap: Leap::default() })
    });
}

/// `share` in whole tenths, 0 to 10.
fn tenth(share: f64) -> u8 {
    (0_u8..10).filter(|&k| f32_of(share * 10.0) > f32::from(k)).fold(0, |n, _| n + 1)
}

/// How the line hangs, in words.
pub(crate) fn words(line: &Hangs) -> String {
    let ice = line.span.glaze.value() * 1e3;
    if line.span.down {
        return format!("power line: down, under {ice:.0} mm of ice");
    }
    format!(
        "power line, 100 m span: {ice:.1} mm of ice, {:.2} kg/m, pulled to {:.0} % of its strength, sags {:.2} m",
        line.span.ice().value(),
        100.0 * line.pull,
        line.sag.value(),
    )
}

/// The line's reading under `ray`, on bench 2.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let line = lab.storm.yard()?.line();
    let whole = Shape::cuboid(DVec3::new(line.span.length.value() * SCALE, POLE * SCALE, 1.0));
    hit_shape(ray, whole, at(lab, 0.0, 0.5 * POLE), DQuat::IDENTITY).map(|_| words(&line))
}
