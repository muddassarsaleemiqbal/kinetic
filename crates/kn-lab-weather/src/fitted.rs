//! What bench 2's yard has fitted: the shed west of the row under its solar panels, which darken the more light they take and
//! whiten under the snow lying on them, its window lit while its inverter runs; and the windscreens of the two pickups in the
//! open, dark where they are clear and white with the ice and the snow. The pointer on the shed reads it.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_stress::weather::{Fitted, Item, Powered};

use crate::sim::Lab;
use crate::yard::at;

/// The shed: how far west of the row's first thing it stands, and its size, lab units.
const WEST: f64 = 8.0;
const SHED: DVec3 = DVec3::new(6.0, 3.0, 5.0);
/// The panels' slope, rad: the shed's own 40°.
const SLOPE: f64 = 0.698;
/// How many times over the snow on the panels is drawn, lab units a metre, and the light a panel is drawn brightest at, W/m².
const SNOW: f64 = 6.0;
const NOON: f64 = 900.0;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// The shed's walls, and its window lit or dark.
    Walls,
    /// The window, lit or dark.
    Window(bool),
    /// The panels, by the tenths of a noon's light on them.
    Panels(u8),
    /// The snow on them.
    Snow,
    /// A pickup's windscreen, by the tenths of it that are clear.
    Glass(u8, u8),
}

/// Where the shed stands.
fn stands(lab: &Lab) -> DVec3 {
    at(lab, 0) - DVec3::X * WEST
}

/// `share` in whole tenths, 0 to 10.
fn tenth(share: f64) -> u8 {
    (0_u8..10).filter(|&k| share * 10.0 > f64::from(k) + 0.5).fold(0, |n, _| n + 1)
}

/// Draws the shed and the two windscreens as they stand.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Part>) {
    let mut parts = Vec::new();
    if let Some(yard) = lab.storm.yard() {
        let (shed, foot) = (yard.fittings().shed(), stands(&lab));
        let block = |up: DVec3, size: DVec3| Placed::at(foot + up).scaled(size.as_vec3());
        parts.push((Part::Walls, block(DVec3::Y * 0.5 * SHED.y, SHED)));
        let window = DVec3::new(-1.4, 1.6, 0.5 * SHED.z);
        parts.push((Part::Window(shed.on), block(window, DVec3::new(1.4, 1.0, 0.1))));
        let sloped = Placed { rotation: DQuat::from_rotation_x(SLOPE), ..Placed::at(foot + DVec3::Y * (SHED.y + 1.8)) };
        let panels = DVec3::new(5.4, 0.12, 4.6);
        parts.push((Part::Panels(tenth(shed.light.value() / NOON)), sloped.scaled(panels.as_vec3())));
        let deep = shed.snow.value() * SNOW;
        if deep > 0.0 {
            let over = sloped.position + sloped.rotation * DVec3::Y * (0.06 + 0.5 * deep);
            let size = DVec3::new(panels.x, deep, panels.z).as_vec3();
            parts.push((Part::Snow, Placed { position: over, ..sloped }.scaled(size)));
        }
        for (n, car) in (0_u8..).zip(yard.fittings().cars()) {
            let up = DVec3::new(0.0, 2.15, 1.2);
            let raked = Placed { rotation: DQuat::from_rotation_x(-0.6), ..Placed::at(at(&lab, usize::from(n)) + up) };
            let size = DVec3::new(2.1, 1.1, 0.08).as_vec3();
            parts.push((Part::Glass(n, tenth(car.clear)), raked.scaled(size)));
        }
    }
    cast.show(parts.into_iter().map(|(part, place)| (part, place, part)), |part, wardrobe| {
        let blend = |a: [f32; 3], b: [f32; 3], tenths: u8| {
            let [r, g, b] = crate::overlay::mix(a, b, f32::from(tenths) / 10.0);
            Color::srgb(r, g, b)
        };
        let colour = match part {
            Part::Walls => Color::srgb(0.45, 0.3, 0.2),
            Part::Window(true) => Color::srgb(1.0, 0.85, 0.45),
            Part::Window(false) => Color::srgb(0.1, 0.1, 0.12),
            Part::Panels(light) => blend([0.03, 0.05, 0.15], [0.15, 0.35, 0.85], light),
            Part::Snow => Color::srgb(0.95, 0.96, 1.0),
            Part::Glass(_, clear) => blend([0.95, 0.96, 1.0], [0.08, 0.14, 0.18], clear),
        };
        let material = StandardMaterial { base_color: colour, unlit: true, ..default() };
        let mesh = wardrobe.meshes.add(Cuboid::from_length(1.0));
        Some(Dress { mesh, paint: wardrobe.materials.add(material), mark: None, leap: Leap::default() })
    });
}

/// How the shed does, in words.
pub(crate) fn power(shed: &Powered) -> String {
    let [makes, uses] = shed.power;
    let snow = shed.snow.value() * 100.0;
    let white = if snow > 0.0 { format!(" under {snow:.1} cm of snow") } else { String::new() };
    let runs = if shed.on { "" } else { ", its inverter off for want of charge" };
    format!(
        "solar shed: {:.0} W/m² on its panels{white}, making {:.0} W and using {:.0}; battery {:.0} %{runs}",
        shed.light.value(),
        makes.value(),
        uses.value(),
        shed.charge * 100.0,
    )
}

/// How a pickup's windscreen and air filter are, in words.
pub(crate) fn glass(item: Item, car: &Fitted) -> String {
    let [water, ice, snow] = car.bears;
    let mut lies = Vec::new();
    for (mass, what) in [(water, "water"), (ice, "ice"), (snow, "snow")] {
        if mass >= 1.0 {
            lies.push(format!("{mass:.0} g/m² of {what}"));
        }
    }
    let lies = if lies.is_empty() { "clean".to_owned() } else { lies.join(", ") };
    let ends = match car.wipes {
        None => "parked".to_owned(),
        Some((_, true)) => "its wipers frozen in".to_owned(),
        Some((strokes, false)) => {
            format!(
                "wipers at {strokes:.0} a minute, demister on, air filter {:.1} times as hard to breathe through",
                car.filter
            )
        }
    };
    format!("{}: windscreen {:.0} % clear, {lies}; {ends}", item.name(), car.clear * 100.0)
}

/// The shed's reading under `ray`, on bench 2.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let shed = lab.storm.yard()?.fittings().shed();
    let tall = DVec3::new(SHED.x, SHED.y + 3.5, SHED.z);
    hit_shape(ray, Shape::cuboid(tall), stands(lab) + DVec3::Y * 0.5 * tall.y, DQuat::IDENTITY).map(|_| power(&shed))
}
