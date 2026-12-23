//! Bench 5's mast yard, drawn south of the town, clear of the panel, at a seventh of a map unit a metre: the two masts, each with its shed,
//! the crane between them, the two petrol tanks, which burn once a flash lights them, two sailing boats on their water, a helicopter
//! whose rotors turn, the two people, two lorries whose hazard lamps go out with their electronics, and, once a round of strokes has come down, each stroke as a yellow bar from where its
//! leader hung to what it went to, with the edge of the shelter the rolling sphere leaves each mast as a row of dots.
//! The pointer on a thing reads what the last round did to it.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::beat::seen;
use kn_shell::draw::f32_of;
use kn_shell::tip::hit_shape;
use kn_stress::weather::{MastYard, PEOPLE, ROTORS, SAILS, Struck, TRUCKS, Thing};
use kn_weather_lightning::{Harm, Water};

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Lab units a metre, how far south of the map's centre the yard lies and how far over the relief under it.
const SCALE: f64 = 0.14;
const SOUTH: f64 = 54.0;
const RAISE: f64 = 3.0;
/// The yard's middle and its length along it, m.
const MIDDLE: f64 = -40.0;
const LONG: f64 = 1_040.0;
/// Dots along each side of a mast's shelter.
const DOTS: u32 = 16;

/// The helicopter's two rotors, their hubs along from it and under its top, m, and their radii, m.
const HUBS: [((f64, f64), f64); 2] = [((0.0, 0.0), 8.0), ((-12.0, -1.5), 2.0)];
/// How much of a blade a strong flash takes, for the eye's sake three times what AAIB 11/99 found gone.
const TIP: f64 = 0.4;

/// A length of blade on the helicopter: its rotor, the middle of it out from the hub, m, and whether it is the tip that can go.
#[derive(Component, Clone, Copy)]
pub(crate) struct Vane {
    rotor: usize,
    out: f64,
    tip: bool,
}

impl Vane {
    /// Where it is now, the hub at the yard's place for it.
    fn placed(self, lab: &Lab, turned: [f64; 2]) -> Option<Placed> {
        let ((off, up), _) = *HUBS.get(self.rotor)?;
        let (along, tall) = Thing::Helicopter.stands();
        let (angle, rate) = (*turned.get(self.rotor)?, *ROTORS.get(self.rotor)?);
        let axis = if self.rotor == 0 { DVec3::Y } else { DVec3::Z };
        let hub = at(lab, along + off, tall + up);
        let turn = DQuat::from_axis_angle(axis, angle);
        let place = Placed::at(hub + turn * DVec3::X * (self.out * SCALE)).turned(turn);
        Some(place.whirling_about(axis * rate, hub))
    }
}

/// The veils the helicopter's blades blur into.
fn discs(lab: &Lab) -> [(Cylinder, StandardMaterial, Placed); 2] {
    let (along, tall) = Thing::Helicopter.stands();
    let mut flat = DQuat::IDENTITY;
    HUBS.map(|((off, up), radius)| {
        let place = Placed::at(at(lab, along + off, tall + up)).turned(flat);
        // The next lies on its side: the tail's.
        flat = DQuat::from_rotation_arc(DVec3::Y, DVec3::Z);
        let base_color = Color::srgba(0.2, 0.2, 0.22, 0.3);
        let veil = StandardMaterial { base_color, alpha_mode: AlphaMode::Blend, unlit: true, ..default() };
        (Cylinder::new(f32_of(radius * SCALE), 0.02), veil, place)
    })
}

/// Turns the helicopter's rotors, one tip hidden once a flash has taken it. At speed the blades thin away into their disc, and in slow
/// motion they are there to follow.
pub(crate) fn turn(lab: Res<Lab>, time: Res<Time<Virtual>>, mut vanes: Query<(&Vane, &mut Placed, &mut Visibility)>) {
    let Some(yard) = &lab.masts else { return };
    for (vane, mut placed, mut shown) in &mut vanes {
        if let Some(now) = vane.placed(&lab, yard.turned()) {
            let rate = ROTORS.get(vane.rotor).copied().unwrap_or(0.0);
            let there = seen(rate, time.relative_speed_f64()).max(0.02);
            *placed = now.scaled(Vec3::new(1.0, there, there));
        }
        *shown = if vane.tip && yard.tipped() { Visibility::Hidden } else { Visibility::Inherited };
    }
}

/// Everything of the yard's, taken away with the bench.
#[derive(Component)]
pub(crate) struct Prop;

/// What a round leaves, taken away at the next.
#[derive(Component)]
pub(crate) struct Mark;

/// The build the yard was drawn for, and the round.
#[derive(Default)]
pub(crate) struct Drawn {
    build: Option<u32>,
    round: Option<usize>,
}

/// Where the point `along` the yard and `up` over its ground is drawn, both in metres.
fn at(lab: &Lab, along: f64, up: f64) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    foot + DVec3::new((along - MIDDLE) * SCALE, RAISE + up * SCALE, SOUTH)
}

/// A box: its size, how far along from its thing's place and how high its middle is, m, and its colour.
type Block = (DVec3, (f64, f64), [f32; 3]);

/// A thing's boxes, the first the one the pointer finds it by.
fn looks(thing: Thing) -> Vec<Block> {
    let tall = thing.stands().1;
    let one = |x: f64, z: f64, colour| vec![(DVec3::new(x, tall, z), (0.0, 0.5 * tall), colour)];
    let white = [0.92, 0.93, 0.95];
    match thing {
        Thing::Mast(_) => one(2.0, 2.0, [0.75, 0.78, 0.82]),
        Thing::Shed(_) => one(20.0, 15.0, [0.45, 0.5, 0.55]),
        Thing::Tank { .. } => one(9.0, 9.0, [0.8, 0.82, 0.78]),
        Thing::Crane | Thing::Open => one(3.0, 3.0, [0.95, 0.6, 0.1]),
        Thing::Boat(water) => vec![
            (DVec3::new(9.0, 2.0, 3.5), (0.0, 1.0), white),
            (DVec3::new(0.9, SAILS - 2.0, 0.9), (0.5, 0.5 * SAILS + 1.0), white),
            (
                DVec3::new(40.0, 0.4, 40.0),
                (0.0, 0.1),
                if water == Water::Sea { [0.1, 0.25, 0.4] } else { [0.2, 0.4, 0.38] },
            ),
        ],
        Thing::Helicopter => vec![
            (DVec3::new(7.0, 3.5, 3.5), (0.0, tall - 2.0), [0.8, 0.3, 0.2]),
            (DVec3::new(9.0, 1.0, 1.0), (-7.5, tall - 1.5), [0.8, 0.3, 0.2]),
        ],
    }
}

/// Draws the yard when bench 5 is built and each round's strokes when it comes down.
pub(crate) fn draw(
    mut commands: Commands,
    lab: Res<Lab>,
    mut drawn: Local<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    (props, marks): (Query<Entity, With<Prop>>, Query<Entity, With<Mark>>),
) {
    let round = lab.masts.as_ref().map(MastYard::rounds);
    let (built, struck) = (drawn.build != Some(lab.build), drawn.round != round);
    if !built && !struck {
        return;
    }
    *drawn = Drawn { build: Some(lab.build), round };
    for entity in &marks {
        commands.entity(entity).despawn();
    }
    if built && lab.masts.is_some() {
        for (disc, veil, place) in discs(&lab) {
            commands.spawn((Prop, Mesh3d(meshes.add(disc)), MeshMaterial3d(materials.add(veil)), place));
        }
    }
    let mut block = |size: DVec3, [r, g, b]: [f32; 3]| {
        let material = StandardMaterial { base_color: Color::srgb(r, g, b), unlit: true, ..default() };
        (Mesh3d(meshes.add(Cuboid::from_size((size * SCALE).as_vec3()))), MeshMaterial3d(materials.add(material)))
    };
    if built {
        for entity in &props {
            commands.entity(entity).despawn();
        }
    }
    let Some(yard) = &lab.masts else { return };
    if built {
        let slab = block(DVec3::new(LONG, 1.0, 40.0), [0.3, 0.32, 0.26]);
        commands.spawn((Prop, slab, Placed::at(at(&lab, MIDDLE, -0.6))));
        for thing in Thing::TALL {
            for (size, (off, up), colour) in looks(thing) {
                let place = Placed::at(at(&lab, thing.stands().0 + off, up));
                commands.spawn((Prop, block(size, colour), place));
            }
        }
        for (rotor, (_, radius)) in HUBS.into_iter().enumerate() {
            let whole = (0.5 * radius, radius, false);
            let stub = 1.0 - TIP;
            for (out, long, tip) in [
                whole,
                (-0.5 * stub * radius, stub * radius, false),
                (-(1.0 - 0.5 * TIP) * radius, TIP * radius, rotor == 1),
            ] {
                let vane = Vane { rotor, out, tip };
                let thin = 0.05 * radius.max(5.0);
                let blade = block(DVec3::new(long, thin, thin), [0.2, 0.2, 0.22]);
                if let Some(placed) = vane.placed(&lab, yard.turned()) {
                    commands.spawn((Prop, vane, blade, placed));
                }
            }
        }
        for away in PEOPLE {
            let along = Thing::Open.stands().0 + away;
            let person = block(DVec3::new(1.5, 1.8, 1.5), [0.95, 0.55, 0.35]);
            commands.spawn((Prop, person, Placed::at(at(&lab, along, 0.9))));
        }
    }
    let (ahead, aside) = TRUCKS;
    for (side, dead) in [-1.0, 1.0].into_iter().zip(yard.dead()) {
        let across = DVec3::Z * (side * aside * SCALE);
        let along = Thing::Open.stands().0 + ahead;
        let lamp = if dead { [0.12, 0.1, 0.08] } else { [1.0, 0.62, 0.1] };
        for (size, (off, up), colour) in [
            (DVec3::new(2.4, 3.2, 2.5), (6.6, 1.9), [0.2, 0.35, 0.6]),
            (DVec3::new(12.0, 2.8, 2.5), (-1.0, 2.4), [0.8, 0.8, 0.78]),
            (DVec3::new(0.4, 0.8, 2.6), (7.9, 1.2), lamp),
            (DVec3::new(0.4, 0.8, 2.6), (-7.1, 1.2), lamp),
        ] {
            commands.spawn((Mark, block(size, colour), Placed::at(at(&lab, along + off, up) + across)));
        }
    }
    if yard.struck().is_empty() {
        return;
    }
    let sphere = yard.stroke().striking_distance().value();
    for s in yard.struck() {
        // The leader hangs over what it came down over, a sphere's radius from what it goes to.
        let ((over, _), (along, top)) = (s.over.stands(), s.went.stands());
        let (dx, reach) = (along - over, (sphere * sphere - (along - over) * (along - over)).max(0.0));
        let up = kn_math::det::sqrt(reach);
        let middle = Placed {
            rotation: DQuat::from_rotation_arc(DVec3::Y, DVec3::new(dx, -up, 0.0).normalize_or(DVec3::Y)),
            ..Placed::at(at(&lab, over + 0.5 * dx, top + 0.5 * up))
        };
        commands.spawn((Mark, block(DVec3::new(0.8, sphere, 0.8), [1.0, 0.95, 0.3]), middle));
    }
    for s in yard.struck().iter().filter(|s| s.burnt.is_some_and(|(_, lit)| lit)) {
        let (along, top) = s.went.stands();
        let flame = block(DVec3::new(6.0, 12.0, 6.0), [1.0, 0.45, 0.1]);
        commands.spawn((Mark, flame, Placed::at(at(&lab, along, top + 6.0))));
    }
    let wide = yard.shelter().value();
    for mast in Thing::TALL.into_iter().filter(|t| matches!(t, Thing::Mast(_))) {
        for k in 0..DOTS {
            let x = wide * (f64::from(k) + 0.5) / f64::from(DOTS);
            let up = sphere - kn_math::det::sqrt((sphere * sphere - (wide - x) * (wide - x)).max(0.0));
            for side in [-1.0, 1.0] {
                let spot = Placed::at(at(&lab, mast.stands().0 + side * x, up + 0.6));
                commands.spawn((Mark, block(DVec3::splat(1.6), [0.4, 0.95, 0.6]), spot));
            }
        }
    }
}

/// What a stroke did, in words.
pub(crate) fn words(s: &Struck) -> String {
    if let Some([near, far]) = &s.shocks {
        let of = |harm: Harm| match harm {
            Harm::Felt => "feels it",
            Harm::Falls => "falls",
            Harm::Heart => "may die",
        };
        let [close, off] = PEOPLE;
        let lorries = s.leads.map_or_else(String::new, |[bare, kept]| {
            let unit = if bare.dead { "which kills its brake unit" } else { "which its brake unit stands" };
            let took = kept.took.map_or("nothing".to_owned(), |w| format!("{:.2} J", w.value()));
            format!(
                "; {:.0} V round a lorry's trailer lead, {unit}; the other's diode takes {took}",
                bare.volts.value()
            )
        });
        return format!(
            "open ground: {close:.0} m off a pace takes {:.1} kV and a person {}, {off:.0} m off {:.1} kV and one {}{lorries}",
            near.across.value() * 1e-3,
            of(near.harm()),
            far.across.value() * 1e-3,
            of(far.harm()),
        );
    }
    if let Some((hole, lit)) = &s.burnt {
        let Some(hole) = hole else { return format!("{}: its roof holds", s.went.name()) };
        let lit = if *lit { ", lights the vapour" } else { "" };
        return format!("{}: burns a {:.0} mm² hole through its roof{lit}", s.went.name(), hole.value() * 1e6);
    }
    if let Some(boat) = &s.boat {
        let rise = format!("{}: its plate rises {:.0} kV", s.went.name(), boat.rise.value() * 1e-3);
        return match (&boat.hole, boat.parted) {
            (None, _) => format!("{rise}, and the water takes the stroke"),
            (Some(hole), false) => {
                format!("{rise} and it goes out through a {:.0} mm² hole in the hull", hole.value() * 1e6)
            }
            (Some(hole), true) => {
                format!("{rise}, its strap melts through and it goes out through a {:.0} mm² hole", hole.value() * 1e6)
            }
        };
    }
    if let Some(carried) = s.blade {
        let what = if carried {
            "its tail blade's strip carries it"
        } else {
            "its tail blade's strip boils away, the tip with it"
        };
        return format!("{}: {what}", s.went.name());
    }
    if let Some(deep) = s.cratered {
        return format!("{}: {:.2} mm craters under the balls of its slewing ring", s.went.name(), deep.value() * 1e3);
    }
    let Some((rod, rise)) = &s.rise else { return format!("over {}: went to {}", s.over.name(), s.went.name()) };
    format!(
        "over {}: went to {}; its rod {:.1} ohm, foot up {:.2} MV, top {:.2} MV{}",
        s.over.name(),
        s.went.name(),
        rod.value(),
        rise.foot.value() * 1e-6,
        rise.top.value() * 1e-6,
        if rise.backflash { ", flashes over to an 11 kV service" } else { "" },
    )
}

/// The reading of the thing under `ray`, on bench 5.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let yard = lab.masts.as_ref()?;
    let hit = |thing: Thing| {
        let (size, (off, up), _) = looks(thing).first().copied()?;
        let size = size + DVec3::new(2.0, 0.0, 2.0);
        hit_shape(ray, Shape::cuboid(size * SCALE), at(lab, thing.stands().0 + off, up), DQuat::IDENTITY)
    };
    let nearest = Thing::TALL.into_iter().filter_map(|t| Some((hit(t)?, t)));
    let (_, thing) = nearest.min_by(|a, b| a.0.total_cmp(&b.0))?;
    let last = yard.struck().iter().find(|s| s.went == thing).map(words);
    let quiet = if yard.struck().is_empty() { "no stroke yet (M)" } else { "the last round left it alone" };
    Some(last.unwrap_or_else(|| format!("{}: {quiet}", thing.name())))
}
