//! Bench 3's snowplough, drawn south of the braking lanes at eight tenths of a map unit a metre: its field as one
//! sheet, the snow standing four times over and shaded by its slope, grey where the road shows through; the truck, and
//! its blade turned aside. The pointer on the field reads the snow under it.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::draw::f32_of;
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Leap, Paint, Placed, Wardrobe};
use kn_stress::weather::{Plough, Ploughing};
use kn_units::Meters;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Lab units a metre, the snow's stretch upward, how far south of the map's centre the field begins and how far over the
/// relief it lies.
const SCALE: f64 = 0.8;
const STRETCH: f64 = 4.0;
const SOUTH: f64 = 32.0;
const RAISE: f64 = 3.0;
/// The sheet's grain, m.
const GRAIN: f64 = 0.5;
/// The truck's wheels' radius and width, m, and how far along its body their axles stand from its middle.
const WHEEL: [f64; 2] = [0.5, 0.35];
const AXLES: f64 = 0.3;
/// Snow thinner than this shows the road, m.
const BARE: f64 = 0.03;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// The field.
    Snow,
    /// The truck.
    Truck,
    /// Its blade.
    Blade,
    /// One of its wheels.
    Wheel(u8),
    /// The hedge across the wind at the field's far edge.
    Hedge,
}

/// Where the point `along` the lane, `up` and `across` it, in metres, is drawn.
fn at(lab: &Lab, along: f64, up: f64, across: f64) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    let [long, _] = Plough::size();
    foot + DVec3::new((along - 0.5 * long) * SCALE, RAISE + up * SCALE, SOUTH + across * SCALE)
}

/// How thick the hedge is drawn, m.
const HEDGE_THICK: f64 = 0.4;

/// How deep the snow lies at a place, m, cover and thrown.
fn deep(plough: &Plough, along: f64, across: f64) -> f64 {
    let [cover, thrown] = plough.snow(Meters::new(along), Meters::new(across));
    cover.value() + thrown.value()
}

/// The field's sheet, from its own corner.
fn sheet(plough: &Plough) -> Mesh {
    let [long, wide] = Plough::size();
    let (columns, rows) = (steps(long), steps(wide));
    let (mut positions, mut colours, mut indices) = (Vec::new(), Vec::new(), Vec::new());
    for j in 0..rows {
        for i in 0..columns {
            let (x, z) = ((f64::from(i) + 0.5) * GRAIN, (f64::from(j) + 0.5) * GRAIN);
            let h = deep(plough, x, z);
            positions.push([f32_of(x * SCALE), f32_of(h * STRETCH * SCALE), f32_of(z * SCALE)]);
            // Lit from the north-west: a face rising south or east is in the light.
            let rise = deep(plough, x, (z + GRAIN).min(wide - 0.01)) - deep(plough, x, (z - GRAIN).max(0.0));
            let light = f32_of((0.86 + 0.5 * rise / GRAIN).clamp(0.45, 1.0));
            let snowed = f32_of((h / BARE - 0.5).clamp(0.0, 1.0));
            let mix = |road: f32, snow: f32| road + (snow * light - road) * snowed;
            colours.push([mix(0.2, 0.95), mix(0.2, 0.97), mix(0.21, 1.0), 1.0]);
            if i + 1 < columns && j + 1 < rows {
                let a = j * columns + i;
                let b = a + columns;
                indices.extend([a, b, a + 1, a + 1, b, b + 1]);
            }
        }
    }
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(indices))
}

/// The grains in `length`.
fn steps(length: f64) -> u32 {
    (1..=4096).find(|&n| f64::from(n) * GRAIN >= length).unwrap_or(1)
}

/// Draws the field and the plough where the solver has them.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>, mut drawn: Local<Option<(u32, u64, bool)>>) {
    let Some(plough) = &lab.plough else {
        if drawn.take().is_some() {
            cast.clear();
        }
        return;
    };
    let block = |shape: DVec3, rgb: [u8; 3]| (shape * SCALE, rgb);
    let (x, wide) = (plough.along(), Plough::MIDDLE);
    let turned = DQuat::from_rotation_y(Plough::TURNED.to_radians());
    let [long, tall] = Plough::BLADE;
    let blade = Placed { rotation: turned, ..Placed::at(at(&lab, x + Plough::AHEAD, 0.5 * tall, wide)) };
    // They have rolled as far as the truck has come.
    let [radius, broad] = WHEEL;
    let tyre = Shape::Cylinder { radius: Meters::new(radius * SCALE), half_length: Meters::new(0.5 * broad * SCALE) };
    let rolled = DQuat::from_rotation_z(-x / radius) * DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    let corners = [(AXLES, 0.5), (AXLES, -0.5), (-AXLES, 0.5), (-AXLES, -0.5)];
    let wheels = (0_u8..).zip(corners).map(|(n, (ahead, aside))| {
        let middle = at(&lab, x + ahead * Plough::BODY.x, radius, wide + aside * (Plough::BODY.z - broad + 0.1));
        (Part::Wheel(n), Placed::at(middle).turned(rolled), None)
    });
    let [high, _, across] = Plough::HEDGE;
    let [long_field, _] = Plough::size();
    let bodies = [
        (
            Part::Hedge,
            Placed::at(at(&lab, 0.5 * long_field, 0.5 * high, across)),
            Some(block(DVec3::new(long_field, high, HEDGE_THICK), [38, 82, 44])),
        ),
        (
            Part::Truck,
            Placed::at(at(&lab, x, 0.5 * Plough::BODY.y + 0.6, wide)),
            Some(block(Plough::BODY, [235, 130, 20])),
        ),
        (Part::Blade, blade, Some(block(DVec3::new(0.25, tall, long), [250, 210, 40]))),
    ];
    cast.show(bodies.into_iter().chain(wheels), |block, wardrobe: &mut Wardrobe| {
        let Some((size, [r, g, b])) = block else {
            return Some(wardrobe.plain(tyre, Paint { rgb: [44, 44, 48], metal: false }));
        };
        let material = StandardMaterial { base_color: Color::srgb_u8(r, g, b), unlit: true, ..default() };
        let mesh = wardrobe.meshes.add(Cuboid::from_size(size.as_vec3()));
        Some(Dress { mesh, paint: wardrobe.materials.add(material), mark: None, leap: Leap::default() })
    });
    // The field changes under the blade and, a minute a beat, under the wind.
    let now = (lab.build, plough.minutes(), plough.clearing());
    if *drawn == Some(now) && !plough.clearing() {
        return;
    }
    *drawn = Some(now);
    cast.lay(Part::Snow, Placed::at(at(&lab, 0.0, 0.0, 0.0)), sheet(plough), |wardrobe| {
        wardrobe.materials.add(StandardMaterial { base_color: Color::WHITE, unlit: true, ..default() })
    });
}

/// How the plough and the wind get on, in words.
pub(crate) fn words(plough: &Plough) -> String {
    let [_, loose] = plough.mass();
    match plough.doing() {
        Ploughing::Clearing => format!(
            "snowplough: its blade clears 150 mm down to 20, {:.1} kN on it, {:.1} t of snow turned aside",
            plough.draft().value() * 1e-3,
            loose * 1e-3
        ),
        Ploughing::Drifting | Ploughing::Shut => {
            let (filled, deep) = plough.hedge();
            format!(
                "snowplough: {:.0} min of {:.0} m/s wind across the lane: {:.0} mm of snow in it, {:.0} mm against the hedge, \
                 {:.0} % of what it holds (P ploughs again)",
                f64::from(u32::try_from(plough.minutes()).unwrap_or(u32::MAX)),
                Plough::WIND,
                plough.lane() * 1e3,
                deep.value() * 1e3,
                100.0 * filled
            )
        }
    }
}

/// The reading of the snow under `ray`, on bench 3.
pub(crate) fn said(lab: &Lab, (from, way): (DVec3, DVec3)) -> Option<String> {
    let plough = lab.plough.as_ref()?;
    let [long, wide] = Plough::size();
    let slab = Shape::cuboid(DVec3::new(long * SCALE, 0.02, wide * SCALE));
    let far = hit_shape((from, way), slab, at(lab, 0.5 * long, 0.1, 0.5 * wide), DQuat::IDENTITY)?;
    let p = (from + way * far - at(lab, 0.0, 0.0, 0.0)) / SCALE;
    let [cover, thrown] = plough.snow(Meters::new(p.x), Meters::new(p.z)).map(|d| d.value() * 1e3);
    let bank = if thrown >= 1.0 { format!(", {thrown:.0} mm thrown up by the plough") } else { String::new() };
    Some(format!("{cover:.0} mm of snow cover{bank}"))
}
