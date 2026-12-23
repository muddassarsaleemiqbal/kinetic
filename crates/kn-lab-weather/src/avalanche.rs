//! Bench 3's two snowed-up slopes over a road (`weather-precip.md` §2.3), drawn west of the map at half a map unit a metre: the ground, the snow that lies on it and the snow that runs down it as one
//! sheet, grey where the road shows through and brown where the slope does, and the parked car. The pointer on it reads the snow.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use kn_couple_terrain::Going;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::draw::f32_of;
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Paint, Placed, Wardrobe};
use kn_stress::weather::Avalanche;

use crate::bridge::{SCALE, scaled};
use crate::map::{ground, place, real};
use crate::sim::Lab;

/// How far west of the map's centre the slopes' middle is, how far south of it (north, if negative) they begin and how far over the relief they stand, lab units.
const WEST: f64 = 92.0;
const SOUTH: f64 = -44.0;
const RAISE: f64 = 3.0;
/// The sheet's grain, m, and the snow that hides what is under it.
const GRAIN: f64 = 1.0;
const BARE: f64 = 0.03;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// The ground under its snow.
    Snow,
    /// The car.
    Car,
}

/// Where the point `p` of the slopes, m, is drawn.
fn at(lab: &Lab, p: DVec3) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    foot + DVec3::new((p.x - 0.5 * Avalanche::SIZE[0]) * SCALE - WEST, RAISE + p.y * SCALE, SOUTH + p.z * SCALE)
}

/// The sheet, from its own corner.
fn sheet(snow: &Avalanche) -> Mesh {
    let [columns, rows] =
        Avalanche::SIZE.map(|long| (1..=4096_u32).find(|&n| f64::from(n) * GRAIN >= long).unwrap_or(1));
    let (mut positions, mut colours, mut indices) = (Vec::new(), Vec::new(), Vec::new());
    let top = |x: f64, z: f64| snow.snow(x, z).into_iter().sum::<f64>();
    let [_, wide] = Avalanche::SIZE;
    for j in 0..rows {
        for i in 0..columns {
            let (x, z) = ((f64::from(i) + 0.5) * GRAIN, (f64::from(j) + 0.5) * GRAIN);
            let [high, deep] = snow.snow(x, z);
            positions.push([f32_of(x * SCALE), f32_of((high + deep) * SCALE), f32_of(z * SCALE)]);
            // Lit from the north and the top of the slope.
            let rise = top(x, (z + GRAIN).min(wide - 0.01)) - top(x, (z - GRAIN).max(0.01));
            let falls = top((x - GRAIN).max(0.01), z) - top((x + GRAIN).min(Avalanche::SIZE[0] - 0.01), z);
            let light = f32_of((0.94 + (0.4 * rise - 0.06 * falls) / GRAIN).clamp(0.4, 1.0));
            let snowed = f32_of((deep / BARE - 0.5).clamp(0.0, 1.0));
            let road = (Avalanche::ROAD[0]..Avalanche::ROAD[1]).contains(&x);
            let under = if road { [0.2, 0.2, 0.21] } else { [0.36, 0.3, 0.22] };
            let mix = |under: f32, snow: f32| under + (snow * light - under) * snowed;
            let [r, g, b] = under;
            colours.push([mix(r, 0.95), mix(g, 0.97), mix(b, 1.0), 1.0]);
            if i + 1 < columns && j + 1 < rows {
                let a = j * columns + i;
                let b = a + columns;
                indices.extend([a, b, a + 1, a + 1, b, b + 1]);
            }
        }
    }
    // The ground cut through along its southern side, so that the slopes stand on something.
    let first = positions.len();
    let edge = (f64::from(rows) - 0.5) * GRAIN;
    for i in 0..columns {
        let x = (f64::from(i) + 0.5) * GRAIN;
        for y in [top(x, edge), -1.0] {
            positions.push([f32_of(x * SCALE), f32_of(y * SCALE), f32_of(edge * SCALE)]);
            colours.push([0.24, 0.2, 0.15, 1.0]);
        }
    }
    let first = u32::try_from(first).unwrap_or(0);
    indices.extend(
        (0..columns.saturating_sub(1)).map(|i| first + 2 * i).flat_map(|a| [a, a + 1, a + 2, a + 2, a + 1, a + 3]),
    );
    Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
        .with_inserted_indices(Indices::U32(indices))
}

/// What the sheet was last drawn of: the bench's build, how many tenths of an hour of storm, and how far it had come.
type Drawn = (u32, u32, Going);

/// Draws the slopes and the car.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>, mut drawn: Local<Option<Drawn>>) {
    let Some(snow) = &lab.avalanche else {
        if drawn.take().is_some() {
            cast.clear();
        }
        return;
    };
    let car = snow.car().map(|pose| {
        let placed = Placed { rotation: pose.rotation, ..Placed::at(at(&lab, pose.position)) };
        (Part::Car, placed, (scaled(Shape::cuboid(Avalanche::CAR)), Paint { rgb: [28, 92, 168], metal: false }))
    });
    cast.show(car, |(shape, paint), wardrobe: &mut Wardrobe| -> Option<Dress> { Some(wardrobe.plain(shape, paint)) });
    let now = (lab.build, snow.tenths(), snow.going());
    if *drawn == Some(now) && snow.going() != Going::Runs {
        return;
    }
    *drawn = Some(now);
    cast.lay(Part::Snow, Placed::at(at(&lab, DVec3::ZERO)), sheet(snow), |wardrobe| {
        wardrobe.materials.add(StandardMaterial { base_color: Color::WHITE, unlit: true, ..default() })
    });
}

/// How the slopes get on, in words.
pub(crate) fn words(snow: &Avalanche) -> String {
    let [(storm, deep), (quiet, old)] = snow.slopes();
    let [deep, old] = [deep, old].map(|d| 100.0 * d.value());
    let still = format!("the other's {old:.0} cm fell in two days and hold {quiet:.1} times over");
    let hours = snow.hours();
    if let Some(rained) = snow.rain() {
        let wet = snow.wet();
        return match snow.goings()[1] {
            Going::Stands => format!(
                "snowed-up slopes: the storm's went after {hours:.0} h; {rained:.1} h of rain on the other has put {wet:.0} % water in the layer under it, and it holds {quiet:.2} times over"
            ),
            Going::Runs => format!(
                "snowed-up slopes: {rained:.1} h of rain took the slope that held, and {:.0} t of it runs",
                snow.runs()
            ),
            Going::Lies => format!(
                "snowed-up slopes: the storm's went after {hours:.0} h, and {rained:.1} h of rain took the other; both lie over the road (Y snows again)"
            ),
        };
    }
    match snow.going() {
        Going::Stands => {
            format!(
                "snowed-up slopes: {deep:.0} cm of new snow after {hours:.0} h of storm hold {storm:.2} times over; {still}"
            )
        }
        Going::Runs => format!("snowed-up slopes: an avalanche of {:.0} t runs; {still}", snow.runs()),
        Going::Lies => {
            format!(
                "snowed-up slopes: the storm's went after {hours:.0} h and lies over the road; {still} (Y snows again)"
            )
        }
    }
}

/// The reading of the snow under `ray`, on bench 3.
pub(crate) fn said(lab: &Lab, (from, way): (DVec3, DVec3)) -> Option<String> {
    let snow = lab.avalanche.as_ref()?;
    let [long, wide] = Avalanche::SIZE;
    // Where the ray goes under the sheet, a quarter of a metre at a time from where it enters the slopes' box.
    let tall = 40.0;
    let block = Shape::cuboid(DVec3::new(long, tall, wide) * SCALE);
    let middle = at(lab, DVec3::new(0.5 * long, 0.5 * tall - 1.0, 0.5 * wide));
    let near = hit_shape((from, way), block, middle, DQuat::IDENTITY)?;
    let corner = at(lab, DVec3::ZERO);
    let point = |n: u32| (from + way * (near + 0.125 * f64::from(n)) - corner) / SCALE;
    let inside = |p: &DVec3| (0.0..long).contains(&p.x) && (0.0..wide).contains(&p.z);
    let hit = (0..1_200).map(point).filter(inside).find(|p| p.y <= snow.snow(p.x, p.z).into_iter().sum::<f64>())?;
    let [_, deep] = snow.snow(hit.x, hit.z);
    Some(format!("{:.0} cm of snow", deep * 100.0))
}
