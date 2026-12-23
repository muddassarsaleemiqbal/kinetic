//! What bench 2's yard has fitted: the shed west of the row under its solar panels, which darken the more light they take and
//! whiten under the snow lying on them, its window lit while its inverter runs; and the windscreens of the two pickups in the
//! open, dark where they are clear and white with the ice and the snow; and a crane's boom laid up west of the shed, whitening with its ice.
//! The black pickup's bonnet goes up on its two struts and stays there or comes down.
//! The black pickup's driver's window goes down into its door and up again as its motor winds it, while its ice lets it.
//! The pointer on the shed or the boom reads it.

use bevy::prelude::*;
use kn_couple_weather::Beam;
use kn_couple_weather::bonnet::Lies;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};
use kn_shell::tip::hit_shape;
use kn_shell::{Cast, Dress, Leap, Placed};
use kn_stress::weather::{Boom, Door, Driven, Fitted, Headlamps, Hood, Item, Powered, Storm, Warmed};
use kn_units::Meters;

use crate::sim::Lab;
use crate::yard::at;

/// The shed: how far west of the row's first thing it stands, and its size, lab units.
const WEST: f64 = 8.0;
const SHED: DVec3 = DVec3::new(6.0, 3.0, 5.0);
/// The panels' slope, rad: the shed's own 40°.
const SLOPE: f64 = 0.698;
/// The oak that shades it: how far east and south of its middle and how tall it is, m, and lab units a metre here.
const OAK: DVec3 = DVec3::new(-6.0, 10.0, 3.5);
const METRE: f64 = 1.1;
/// How many times over the snow on the panels is drawn, lab units a metre, and the light a panel is drawn brightest at, W/m².
const SNOW: f64 = 6.0;
const NOON: f64 = 900.0;

/// The laid-up crane's boom: how far west of the row it has its foot, how many lab units a metre it is drawn at, its length and
/// width, m, its lean, and the ice at which it is drawn white, m.
const FOOT: f64 = 22.0;
const DRAWN: f64 = 0.4;
const BOOM: [f64; 2] = [30.0, 1.2];
const LEAN: f64 = core::f64::consts::FRAC_PI_3;
const WHITE: f64 = 0.01;

/// What is drawn of it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Part {
    /// The shed's walls, and its window lit or dark.
    Walls,
    /// The window, lit or dark.
    Window(bool),
    /// The panels, by the tenths of a noon's light on them.
    Panels(u8),
    /// The running pickup's headlamps, and the air lit ahead of them, dipped or not, by the tenths of a white wall the fog makes it.
    Lamp,
    /// See [`Part::Lamp`].
    Lit(bool, u8),
    /// The snow on them.
    Snow,
    /// The oak beside the shed: its trunk, and its crown, in leaf or bare.
    Trunk,
    /// See [`Part::Trunk`].
    Crown(bool),
    /// The crane's boom, by the tenths of white the ice makes it.
    Boom(u8),
    /// A pickup's windscreen, by the tenths of it that are clear.
    Glass(u8, u8),
    /// A strip of the parked pickup's heated windscreen, by the tenths of it that are clear.
    Strip(u8, u8),
    /// The parked pickup's cab, dark behind its driver's window.
    Behind,
    /// That window's pane.
    Pane,
    /// One of a pickup's two wiper blades.
    Blade(u8, bool),
    /// The parked pickup's bonnet, the dark bay under it, and its two gas struts: the tube or the rod of the left one or the other.
    Hood,
    /// See [`Part::Hood`].
    Bay,
    /// See [`Part::Hood`].
    Stay(bool, bool),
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
        let oak = foot + DVec3::new(OAK.x, 0.0, OAK.z) * METRE;
        let third = OAK.y * METRE / 3.0;
        let up = |high: f64, size: DVec3| Placed::at(oak + DVec3::Y * high).scaled(size.as_vec3());
        parts.push((Part::Trunk, up(0.75 * third, DVec3::new(0.7, 1.5 * third, 0.7))));
        parts.push((Part::Crown(shed.oak.1), up(2.0 * third, DVec3::splat(2.0 * third))));
        let deep = shed.snow.value() * SNOW;
        if deep > 0.0 {
            let over = sloped.position + sloped.rotation * DVec3::Y * (0.06 + 0.5 * deep);
            let size = DVec3::new(panels.x, deep, panels.z).as_vec3();
            parts.push((Part::Snow, Placed { position: over, ..sloped }.scaled(size)));
        }
        let boom = yard.fittings().boom();
        let ([long, wide], ice) = (BOOM.map(|m| m * DRAWN), 2.0 * boom.glaze.value() * DRAWN);
        let lean = DQuat::from_rotation_z(LEAN);
        let base = at(&lab, 0) - DVec3::X * FOOT;
        let leaning = Placed { rotation: lean, ..Placed::at(base + lean * DVec3::X * 0.5 * long) };
        let size = DVec3::new(long, wide + ice, wide + ice).as_vec3();
        parts.push((Part::Boom(tenth(boom.glaze.value() / WHITE)), leaning.scaled(size)));
        for (n, car) in (0_u8..).zip(yard.fittings().cars()) {
            let up = DVec3::new(0.0, 2.15, 1.2);
            let raked = Placed { rotation: DQuat::from_rotation_x(-0.6), ..Placed::at(at(&lab, usize::from(n)) + up) };
            let size = DVec3::new(2.1, 1.1, 0.08).as_vec3();
            if let Some(heated) = car.heated {
                let wide = 2.1 / f64::from(u8::try_from(heated.strips.len()).unwrap_or(1));
                for (k, clear) in (0_u8..).zip(heated.strips) {
                    let aside = raked.rotation * DVec3::X * (wide * (f64::from(k) + 0.5) - 1.05);
                    let strip = Placed { position: raked.position + aside, ..raked };
                    parts.push((Part::Strip(k, tenth(clear)), strip.scaled(DVec3::new(wide, 1.1, 0.08).as_vec3())));
                }
            } else {
                parts.push((Part::Glass(n, tenth(car.clear)), raked.scaled(size)));
            }
            // Its blades from their pivots at the foot of the glass, over it on the side the snow falls on, flat when parked.
            let (swept, face) = (car.swept, DVec3::Z * 0.09);
            for left in [true, false] {
                let pivot = DVec3::new(if left { -0.85 } else { 0.05 }, -0.5, 0.0) + face;
                let turn = DQuat::from_rotation_z(0.1 + swept * core::f64::consts::FRAC_PI_2);
                let blade = raked.position + raked.rotation * (pivot + turn * DVec3::X * 0.45);
                let place = Placed::at(blade).turned(raked.rotation * turn);
                parts.push((Part::Blade(n, left), place.scaled(DVec3::new(0.9, 0.05, 0.04).as_vec3())));
            }
        }
    }
    parts.extend(beams(&lab));
    parts.extend(window(&lab).into_iter().flatten());
    parts.extend(hood(&lab).into_iter().flatten());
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
            Part::Behind => Color::srgb(0.16, 0.13, 0.1),
            Part::Pane => Color::srgb(0.45, 0.6, 0.66),
            Part::Hood => Color::srgb(0.13, 0.13, 0.15),
            Part::Bay => Color::srgb(0.24, 0.22, 0.2),
            Part::Stay(_, true) => Color::srgb(0.75, 0.77, 0.8),
            Part::Stay(_, false) => Color::srgb(0.3, 0.3, 0.33),
            Part::Lamp => Color::srgb(1.0, 0.98, 0.85),
            Part::Lit(_, tenths) => Color::srgba(1.0, 0.98, 0.88, 0.04 + 0.06 * f32::from(tenths)),
            Part::Trunk => Color::srgb(0.3, 0.22, 0.15),
            Part::Crown(true) => Color::srgb(0.2, 0.36, 0.14),
            Part::Crown(false) => Color::srgba(0.42, 0.34, 0.27, 0.45),
            Part::Snow => Color::srgb(0.95, 0.96, 1.0),
            Part::Boom(white) => blend([0.75, 0.45, 0.1], [0.93, 0.95, 1.0], white),
            Part::Blade(..) => Color::srgb(0.62, 0.64, 0.68),
            Part::Glass(_, clear) | Part::Strip(_, clear) => blend([0.95, 0.96, 1.0], [0.08, 0.14, 0.18], clear),
        };
        let alpha_mode = if colour.alpha() < 1.0 { AlphaMode::Blend } else { AlphaMode::Opaque };
        let material = StandardMaterial { base_color: colour, unlit: true, alpha_mode, ..default() };
        let mesh = match part {
            Part::Crown(_) => wardrobe.meshes.add(Sphere::new(0.5)),
            _ => wardrobe.meshes.add(Cuboid::from_length(1.0)),
        };
        Some(Dress { mesh, paint: wardrobe.materials.add(material), mark: None, leap: Leap::default() })
    });
}

/// The running pickup's headlamps in the dark and the air they light: under its flat cut-off on the dipped beam.
fn beams(lab: &Lab) -> Vec<(Part, Placed)> {
    /// The veil that is drawn whitest, cd/m²: what a full beam makes of a fog one sees 50 m in.
    const WALL: f64 = 3.0;
    let Some(lamps) = lab.storm.yard().map(|y| y.fittings().headlamps()).filter(|l| l.dark) else { return Vec::new() };
    let dipped = lamps.beam == Beam::Dipped;
    let [full, low] = lamps.shows;
    let veil = if dipped { low.veil } else { full.veil };
    let nose = at(lab, 1) + DVec3::new(0.0, 1.1, 3.35);
    let high = if dipped { 0.5 } else { 1.5 };
    let drop = if dipped { -0.25 } else { 0.0 };
    let mut out = vec![(
        Part::Lit(dipped, tenth(det::sqrt(veil / WALL).min(1.0))),
        Placed::at(nose + DVec3::new(0.0, drop, 4.5)).scaled(DVec3::new(2.4, high, 9.0).as_vec3()),
    )];
    for x in [-0.9, 0.9] {
        out.push((Part::Lamp, Placed::at(nose + DVec3::X * x).scaled(DVec3::new(0.4, 0.3, 0.12).as_vec3())));
    }
    out
}

/// How the running pickup's headlamps do, in words.
pub(crate) fn headlamps(lamps: &Headlamps) -> String {
    let [full, dipped] = lamps.shows.map(|s| s.far.value());
    let on = match (lamps.dark, lamps.beam) {
        (false, _) => "by day off",
        (true, Beam::Full) => "on full beam",
        (true, Beam::Dipped) => "dipped",
    };
    format!(
        "white pickup's headlamps {on}: on a dark road here a full beam shows someone {full:.0} m off and a dipped one {dipped:.0} m, through {:.2} and {:.2} cd/m² of glare",
        lamps.shows[0].veil, lamps.shows[1].veil
    )
}

/// The parked pickup's driver's window: its opening, and the pane that slides down into the door.
fn window(lab: &Lab) -> Option<[(Part, Placed); 2]> {
    let [open, travel] = lab.storm.yard()?.fittings().door().open.map(Meters::value);
    let side =
        |out: f64, up: f64, size: DVec3| Placed::at(at(lab, 0) + DVec3::new(out, up, -0.2)).scaled(size.as_vec3());
    let (sill, tall) = (1.62, 0.8);
    let hole = side(1.14, sill + 0.5 * tall, DVec3::new(0.06, tall, 1.6));
    // The door is wider than the cab, so the pane sinks into it.
    let pane = side(1.2, sill + tall * (0.5 - open / travel), DVec3::new(0.04, tall, 1.6));
    Some([(Part::Behind, hole), (Part::Pane, pane)])
}

/// The parked pickup's bonnet on its hinge under the windscreen, the bay it opens, and its struts from the wings to it.
fn hood(lab: &Lab) -> Option<[(Part, Placed); 6]> {
    /// Lab units a metre here, the hinge from the pickup's middle, and where a strut stands from it, m forward and up: its foot, and its ball on the bonnet.
    const DRAWN: f64 = 1.45;
    const HINGE: DVec3 = DVec3::new(0.0, 1.63, 1.45);
    let (foot, ball) = (DVec3::new(0.0, -0.06, 0.74) * DRAWN, DVec3::Z * 0.42 * DRAWN);
    let hood = lab.storm.yard()?.fittings().hood();
    let up = DQuat::from_rotation_x(-hood.angle.value());
    let hinge = at(lab, 0) + HINGE;
    let long = 1.25 * DRAWN;
    let lid = Placed::at(hinge + up * DVec3::new(0.0, 0.03, 0.5 * long)).turned(up);
    let bay = Placed::at(hinge + DVec3::new(0.0, -0.025, 0.5 * long));
    let mut parts = [(Part::Hood, lid.scaled(DVec3::new(2.3, 0.05, long).as_vec3())); 6];
    let stays = [-1.0, 1.0].into_iter().flat_map(|side| {
        let aside = DVec3::X * 0.98 * side;
        let (from, to) = (hinge + foot + aside, hinge + up * ball + aside * 0.99);
        let way = to - from;
        let turned = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
        let bar = |reach: f64, thick: f64, end: f64| {
            let middle =
                from + way * end - way.normalize_or(DVec3::X) * (0.5 * reach * if end > 0.5 { 1.0 } else { -1.0 });
            Placed::at(middle).turned(turned).scaled(DVec3::new(reach, thick, thick).as_vec3())
        };
        // Its tube is as long as it is with the rod all the way in; the rod starts inside it.
        let tube = 0.3 * DRAWN;
        [
            (Part::Stay(side > 0.0, false), bar(tube, 0.05, 0.0)),
            (Part::Stay(side > 0.0, true), bar(0.9 * way.length(), 0.025, 1.0)),
        ]
    });
    let rest = core::iter::once((Part::Bay, bay.scaled(DVec3::new(2.2, 0.01, 0.97 * long).as_vec3()))).chain(stays);
    parts.iter_mut().skip(1).zip(rest).for_each(|(slot, part)| *slot = part);
    Some(parts)
}

/// How the parked pickup's heated windscreen is, in words.
pub(crate) fn heated(glass: &Warmed) -> String {
    let runs = if glass.on { format!("on, {:.0} W", glass.power.value()) } else { "off".to_owned() };
    let cut = if glass.whole < 1.0 {
        format!("; cracked, {:.0} % of its wires cut and dead from top to bottom", 100.0 * (1.0 - glass.whole))
    } else {
        String::new()
    };
    let worst = glass.strips.iter().copied().fold(1.0, f64::min) * 100.0;
    format!(
        "I heats its windscreen for 6 minutes (Shift+I drops a branch on it): {runs}, {:.1} Ah drawn, its worst strip {worst:.0} % clear{cut}",
        glass.drawn
    )
}

/// How the parked pickup's bonnet is, in words.
pub(crate) fn bonnet(hood: &Hood) -> String {
    let degrees = hood.angle.value().to_degrees();
    let stands = match hood.lies {
        Lies::Shut if hood.slammed.value() > 0.5 => format!("shut; it came down at {:.1} m/s", hood.slammed.value()),
        Lies::Shut => "shut".to_owned(),
        Lies::Up => "up on its struts".to_owned(),
        Lies::Between => format!("standing {degrees:.0}° open"),
        Lies::Rising => format!("going up, {degrees:.0}°"),
        Lies::Falling => format!("COMING DOWN, {degrees:.0}°"),
    };
    let (years, left, force) = hood.struts;
    let snow = if hood.snow.value() > 0.1 {
        format!(", {:.1} kg/m² of snow on it", hood.snow.value())
    } else {
        String::new()
    };
    format!(
        "J lifts or shuts its bonnet: {stands}{snow}; struts {years:.0} years old (Shift+J ages them), {:.0} % of their gas, {:.0} N each in this air",
        100.0 * left,
        force.value()
    )
}

/// How the parked pickup's window is, in words.
pub(crate) fn door(door: &Door) -> String {
    let [open, travel] = door.open.map(Meters::value);
    let stands = match (open <= 1e-3, open >= travel - 1e-3) {
        (true, _) => "shut".to_owned(),
        (_, true) => "down".to_owned(),
        _ => format!("{:.0} mm open", open * 1e3),
    };
    let amps = door.draws.value();
    let motor = match (door.cut, amps > 20.0, amps > 0.1) {
        (true, ..) => ", its motor cut out until it cools".to_owned(),
        (_, true, _) => format!(", its motor stalled at {amps:.0} A"),
        (_, _, true) => format!(", its motor winding it at {amps:.0} A"),
        _ => String::new(),
    };
    let ice = if door.held { ", frozen to its seals" } else { "" };
    format!("U tries the black pickup's window: {stands}{ice}{motor}")
}

/// How the shed does, in words.
pub(crate) fn power(shed: &Powered) -> String {
    let [makes, uses] = shed.power;
    let snow = shed.snow.value() * 100.0;
    let white = if snow > 0.0 { format!(" under {snow:.1} cm of snow") } else { String::new() };
    let runs = match (shed.on, shed.cold) {
        (false, _) => ", its inverter off for want of charge",
        (true, true) => ", too cold to charge",
        _ => "",
    };
    let shade = match shed.oak {
        (lit, leaves) if lit < 0.995 => {
            let what = if leaves { "the oak" } else { "the bare oak" };
            format!(", {what} keeping {:.0} % of the sun off", 100.0 * (1.0 - lit))
        }
        _ => String::new(),
    };
    format!(
        "solar shed: {:.0} W/m² on its panels{shade}{white}, making {:.0} W and using {:.0}; battery {:.0} % at {:.0} °C in its box{runs}",
        shed.light.value(),
        makes.value(),
        uses.value(),
        shed.charge * 100.0,
        shed.cells[0].to_celsius(),
    )
}

/// How the laid-up boom stands, in words.
pub(crate) fn boom(boom: &Boom) -> String {
    let [wind, bare] = boom.wind;
    if boom.glaze.value() <= 0.0 {
        return format!("crane's boom laid up: no ice, {:.1} kN of wind on it", wind.value() / 1e3);
    }
    format!(
        "crane's boom laid up: {:.1} mm of ice, {:.0} kg, worth {:.0} kg on its empty hook; {:.1} kN of wind on it, {:.1} without the ice",
        boom.glaze.value() * 1e3,
        boom.ice.value(),
        boom.worth.value(),
        wind.value() / 1e3,
        bare.value() / 1e3,
    )
}

/// What the weather has made of the vehicles that drive in `storm`, in words; none where none do.
pub(crate) fn driven(storm: &Storm) -> Option<String> {
    let all: Vec<Driven> = storm.driven().collect();
    let least = |of: fn(&Driven) -> f64| all.iter().map(of).fold(1.0, f64::min) * 100.0;
    let most = all.iter().map(|d| d.filter).fold(1.0, f64::max);
    let shortest = all.iter().map(|d| d.beam.1.value()).fold(f64::INFINITY, f64::min);
    let count = |of: fn(&Driven) -> bool| all.iter().filter(|d| of(d)).count();
    (!all.is_empty()).then(|| {
        format!(
            "{} pickups drive in it: the worst sees {:.0} % through its glass and throws {:.0} % of its beam, which in the dark would show someone {shortest:.0} m off, {} of them dipped for the fog; {} wipe, {} with that fuse blown; \
             air filters up to {most:.1} times as hard to breathe through; hail has dented {} and cracked {} windscreens",
            all.len(),
            least(|d| d.sees),
            least(|d| d.throws),
            count(|d| d.beam.0 == Beam::Dipped),
            count(|d| d.wipes.0 > 1.0),
            count(|d| d.wipes.2),
            count(|d| d.hail.0 > 0),
            count(|d| d.hail.2),
        )
    })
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
    let fittings = lab.storm.yard()?.fittings();
    let lean = DQuat::from_rotation_z(LEAN);
    let [long, wide] = BOOM.map(|m| m * DRAWN);
    let middle = at(lab, 0) - DVec3::X * FOOT + lean * DVec3::X * 0.5 * long;
    if hit_shape(ray, Shape::cuboid(DVec3::new(long, wide, wide)), middle, lean).is_some() {
        return Some(boom(&fittings.boom()));
    }
    let shed = fittings.shed();
    let tall = DVec3::new(SHED.x, SHED.y + 3.5, SHED.z);
    hit_shape(ray, Shape::cuboid(tall), stands(lab) + DVec3::Y * 0.5 * tall.y, DQuat::IDENTITY).map(|_| power(&shed))
}
