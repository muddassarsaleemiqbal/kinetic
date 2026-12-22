//! Bench 2's power line, drawn south of the yard at a quarter of a map unit a metre: three 100 m spans between four poles, their
//! sag drawn four times over and the ice on them eight, whitening as it grows, on the ground once they have parted, and a broken
//! pole lying the way it fell. The pointer on it reads it.

use bevy::prelude::*;
use kn_couple_weather::{Fall, Overhead, Pole};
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
const SCALE: f64 = 0.25;
const SOUTH: f64 = 26.0;
const RAISE: f64 = 3.0;
/// The poles' height, m, and how many times over the sag and the ice are drawn.
const POLE: f64 = 10.0;
/// How high a broken pole's wire and its middle lie, m.
const LIES: f64 = 0.6;
const SAGS: f64 = 4.0;
const THICK: f64 = 8.0;
/// Pieces a span is drawn in, and its bare width, lab units.
const PIECES: u32 = 16;
const BARE: f64 = 0.1;
/// The ice at which the wire is drawn white, m.
const WHITE: f64 = 0.01;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// A pole, counted from the west.
    Pole(u32),
    /// A piece of a span's wire, and the tenth of white it has.
    Wire(u32, u32, u8),
}

/// Where the point `along` the span from its middle and `up` over the ground is drawn, both in metres.
fn at(lab: &Lab, along: f64, up: f64) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    place(lab, half, half, ground(lab, half, half)) + DVec3::new(along * SCALE, RAISE + up * SCALE, SOUTH)
}

/// How high a pole holds the wire, m: a broken one lies on the ground.
fn holds(pole: Option<&Pole>) -> f64 {
    if pole.is_some_and(|p| p.down.is_none()) { POLE } else { LIES }
}

/// The height of a span's wire at `share` of the way along it, m as drawn, its ends held at `ends`.
fn hangs(span: &Overhead, sag: f64, ends: [f64; 2], share: f64) -> f64 {
    let bow = 4.0 * share * (1.0 - share);
    let [west, east] = ends;
    let straight = west + (east - west) * share;
    let drop = if span.down { 4.0 * bow * POLE } else { bow * sag * SAGS };
    (straight - drop).max(0.0)
}

/// A pole `along` the line from its middle, standing, or lying the way it fell.
fn stood(lab: &Lab, along: f64, pole: &Pole) -> Placed {
    let size = DVec3::new(0.3, (POLE + 0.6) * SCALE, 0.3).as_vec3();
    let half = 0.5 * POLE;
    let (middle, turn) = match pole.down {
        None => (at(lab, along, half), DQuat::IDENTITY),
        Some(Fall::Along) => (at(lab, along + half, LIES), DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)),
        Some(Fall::Across) => {
            (at(lab, along, LIES) + DVec3::Z * half * SCALE, DQuat::from_rotation_x(core::f64::consts::FRAC_PI_2))
        }
    };
    Placed { rotation: turn, ..Placed::at(middle) }.scaled(size)
}

/// Draws the poles and the wire as it hangs.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>) {
    let mut parts = Vec::new();
    if let Some(line) = lab.storm.yard().map(kn_stress::weather::Yard::line) {
        let (length, west) = run(&line);
        for (n, pole) in (0_u32..).zip(line.poles) {
            parts.push((Part::Pole(n), stood(&lab, west + f64::from(n) * length, pole), ()));
        }
        for (n, (span, pair)) in (0_u32..).zip(line.spans.iter().zip(line.poles.windows(2))) {
            let ends = [holds(pair.first()), holds(pair.last())];
            let wide = BARE + 2.0 * span.glaze.value() * SCALE * THICK;
            let white = tenth(span.glaze.value() / WHITE);
            let from_west = west + f64::from(n) * length;
            for k in 0..PIECES {
                let end = |k: u32| {
                    let share = f64::from(k) / f64::from(PIECES);
                    at(&lab, from_west + share * length, hangs(span, line.sag.value(), ends, share))
                };
                let (from, to) = (end(k), end(k + 1));
                let turn = DQuat::from_rotation_arc(DVec3::X, (to - from).normalize_or(DVec3::X));
                let place = Placed { rotation: turn, ..Placed::at((from + to) * 0.5) };
                let size = DVec3::new((to - from).length(), wide, wide).as_vec3();
                parts.push((Part::Wire(n, k, white), place.scaled(size), ()));
            }
        }
    }
    cast.show(parts.into_iter().map(|(part, place, ())| (part, place, part)), |part, wardrobe| {
        let colour = match part {
            Part::Pole(_) => Color::srgb(0.42, 0.3, 0.2),
            Part::Wire(.., white) => {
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

/// How long a span is and where the first one starts, m from the line's middle.
fn run(line: &Hangs<'_>) -> (f64, f64) {
    let length = line.spans.first().map_or(0.0, |s| s.length.value());
    (length, -0.5 * length * real(line.spans.len()))
}

/// How the line hangs, in words.
pub(crate) fn words(line: &Hangs<'_>) -> String {
    let down = line.spans.iter().filter(|s| s.down).count();
    let broken = line.poles.iter().filter(|p| p.down.is_some()).count();
    let Some(middle) = line.spans.get(line.spans.len() / 2) else { return "no power line".to_owned() };
    let ice = middle.glaze.value() * 1e3;
    if down > 0 || broken > 0 {
        return format!(
            "power line: {down} of 3 spans parted and {broken} of 4 poles broken, under {ice:.0} mm of ice"
        );
    }
    format!(
        "power line, three 100 m spans: {ice:.1} mm of ice, {:.2} kg/m, pulled to {:.0} % of its strength, sags {:.2} m",
        middle.ice().value(),
        100.0 * line.pull,
        line.sag.value(),
    )
}

/// The line's reading under `ray`, on bench 2.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let line = lab.storm.yard()?.line();
    let whole = Shape::cuboid(DVec3::new(-2.0 * run(&line).1 * SCALE, POLE * SCALE, 1.0));
    hit_shape(ray, whole, at(lab, 0.0, 0.5 * POLE), DQuat::IDENTITY).map(|_| words(&line))
}
