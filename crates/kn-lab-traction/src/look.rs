//! How a scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its material,
//! moved to where the solver has it every beat ([`Cast`]); the light; and the camera, carried with the scene's first machine while `F` holds it.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Material, Pose, Shape};
use kn_shell::beat::seen;
use kn_shell::camera::Flyer;
use kn_shell::crawler::{Crawler, Part};
use kn_shell::draw::f32_of;
use kn_shell::{Cast, Dress, Once, Paint, Placed};
use kn_stress::seen::{Crawling, Moving, Piece};
use kn_stress::traction::train::profile::RADIUS;
use kn_units::Meters;

mod arches;

use crate::palette;
use crate::props;
use crate::sim::{Lab, Monster, Rig, Round, View};

/// The largest body drawn, m³: grounds and roads are left out.
const DRAWN: f64 = 1e5;
/// How far a machine is framed from: back and up, m.
const FRAME: DVec3 = DVec3::new(4.0, 7.0, 16.0);
/// How far bench 5's lone wheelset is framed from, m.
const NEAR: DVec3 = DVec3::new(3.2, 1.6, 3.4);
/// How far a train is framed from, m: low beside it, where its wheels, motors and gears are seen.
const LOW: DVec3 = DVec3::new(6.0, 3.0, 11.0);
/// How far bench 2's vehicle is framed from, m.
const BESIDE: DVec3 = DVec3::new(-7.0, 4.5, 9.0);
/// How far bench 7's corner is framed from, m: from straight ahead, where its links are seen between its wheel and its frame.
const CLOSE: DVec3 = DVec3::new(1.6, 0.4, -0.1);
/// How far bench 9's truck is framed from, m: from its left and ahead, over its hood.
const ALONG: DVec3 = DVec3::new(6.5, 4.0, -9.5);
/// Worn wheel steel.
const WHEELS: [u8; 3] = [92, 88, 86];
/// A tyre's.
const RUBBER: [u8; 3] = [44, 44, 48];
/// How thick the bar across a wheel's face is, m.
const BAR: f32 = 0.03;

/// A railway wheel's radius to its flange, and its width, m.
const RIM: [f64; 2] = [RADIUS + 0.028, 0.135];

/// The least share of such a bar that is drawn: less would be thinner than a pixel.
pub(crate) const LEFT: f32 = 0.02;

impl Round {
    /// How far from the wheel's middle its bars' middles lie, m: a tyre's half in its side, a wheelset's on its rims.
    fn out(self) -> f32 {
        match self {
            Self::Wheelset => 0.83,
            Self::Tyre([_, wide]) => 0.5 * f32_of(wide),
        }
    }

    /// Its paint.
    const fn paint(self) -> [u8; 3] {
        match self {
            Self::Wheelset => WHEELS,
            Self::Tyre(_) => RUBBER,
        }
    }
}

/// Something laid once for a bench and cleared with it.
#[derive(Component)]
pub(crate) struct Laid;

/// What a bench draws that moves or changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A body of one of its worlds.
    Body(usize, BodyId),
    /// One of the parts a body is made of, by its place in their list.
    Part(usize, BodyId, usize),
    /// The bars across the faces of a wheel that is a body.
    Bars(usize, BodyId),
    /// A part of a crawler's tracks, by its place in their list.
    Track(usize),
    /// One of the bench's props, by its place in their list.
    Piece(usize),
    /// A part of a machine whose solver has only what it joins, by its place in their list.
    Built(usize),
}

/// What something is dressed by.
#[derive(Clone, Debug, PartialEq)]
enum What {
    Body(Option<Round>, Shape, Material, Option<[u8; 3]>, (usize, BodyId)),
    Bars(Round, Shape),
    Prop(props::Form, Once<[u8; 3]>),
    Part(Shape, Paint),
}

/// A matt paint.
pub(crate) const fn matt(rgb: [u8; 3]) -> Paint {
    Paint { rgb, metal: false }
}

/// Whether the camera is carried with the scene's first machine, and where that was when it last was.
#[derive(Resource)]
pub(crate) struct Follow {
    pub(crate) on: bool,
    last: Option<DVec3>,
}

impl Default for Follow {
    fn default() -> Self {
        Self { on: true, last: None }
    }
}

/// Where a body at `pose` is, its world laid `aside`.
fn place(pose: &Pose, aside: DVec3, rate: DVec3) -> Placed {
    Placed::at(pose.position + aside).turned(pose.rotation).whirling(rate)
}

/// How a wheel's own `z`, the way it is drawn about, lies in its body: a drum's axle is its shape's `x`, a block's its `z`.
pub(crate) fn axle(shape: &Shape) -> kn_math::DQuat {
    let turn = kn_math::DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    if matches!(shape, Shape::Cylinder { .. }) { turn } else { kn_math::DQuat::IDENTITY }
}

/// The bars across a wheel's two faces, `[long, high]`, their middles `out` from the wheel's own along its axle, so that
/// its turning shows.
fn bars_mesh([long, high]: [f32; 2], out: f32) -> Mesh {
    let bar = |side: f32| Mesh::from(Cuboid::new(long, high, BAR)).translated_by(Vec3::Z * side * out);
    let mut mesh = bar(1.0);
    // The same attributes in each: they always join.
    let _ = mesh.merge(&bar(-1.0));
    mesh
}

/// How a wheel's bars are drawn as `share` of them is seen: that much of their height, and once a fiftieth of it is left,
/// inside the wheel. Drawn slowly into the wheel instead, a bar's face would pass through the wheel's own.
fn stands(kind: Round, share: f32) -> Vec3 {
    let out = kind.out();
    let sunk = 1.0 - (BAR + 0.004) / (out + 0.5 * BAR);
    if share > LEFT { Vec3::new(1.0, share, 1.0) } else { Vec3::new(1.0, LEFT, sunk) }
}

/// A wheelset's wheels on their axle, along its own `z`: each a tread of the rolling radius with its flange inside it.
fn wheelset_mesh() -> Mesh {
    let lie = Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    let drum = |radius: f32, wide: f32, at: f32| {
        Cylinder::new(radius, wide).mesh().resolution(40).build().rotated_by(lie).translated_by(Vec3::Z * at)
    };
    let (tread, flange) = (f32_of(RADIUS), f32_of(RADIUS) + 0.028);
    let mut mesh = drum(0.09, 1.5, 0.0);
    for side in [1.0, -1.0] {
        // S1002's 135 mm rim, its 33 mm flange on the inside, 1,360 mm back to back.
        let parts = [drum(tread, 0.102, side * (0.68 + 0.084)), drum(flange, 0.033, side * (0.68 + 0.0165))];
        for part in parts {
            // The same attributes in each: they always join.
            let _ = mesh.merge(&part);
        }
    }
    mesh
}

/// A tyre `radius` and `wide` on its rim, about its own `z`.
fn tyre_mesh([radius, wide]: [f32; 2]) -> Mesh {
    let lie = Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    Cylinder::new(radius, wide).mesh().resolution(40).build().rotated_by(lie)
}

/// Frames a bench just built.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut follow: ResMut<Follow>, mut camera: Query<&mut Flyer>) {
    if let Ok(mut flyer) = camera.single_mut() {
        if let Rig::Tyre(rig) = &lab.rig {
            let r = rig.wheel().size[0];
            flyer.aim(DVec3::new(3.0 + r, 1.0 + 2.0 * r, 2.2 + 3.0 * r), DVec3::new(0.0, r, 0.0));
        } else if let Some(p) = lab.rig.subject() {
            let from = match lab.rig {
                Rig::Cars(_) | Rig::Crawl(_) => BESIDE,
                Rig::Corner(_) => CLOSE,
                Rig::Haul(_) => ALONG,
                _ if alone(&lab.rig.round()) => NEAR,
                Rig::Railway(ref r) if r.lamps().is_none() => LOW,
                Rig::Monster(ref m) if matches!(**m, Monster::Train(_)) => LOW,
                _ => FRAME,
            };
            flyer.aim(p + from, p);
        }
    }
    follow.last = None;
    lab.drawn = true;
}

/// Whether the bench is one wheelset by itself: it is seen without the load on its boxes, which would hide it.
fn alone(round: &[(BodyId, Round)]) -> bool {
    matches!(round, [(_, Round::Wheelset)])
}

/// A crawler's hull as drawn, `wide` across: the solver's stands over the tracks as the whole machine does, and would hide them.
fn slim(shape: Shape, wide: f64) -> Shape {
    match shape {
        Shape::Box { half_extents: h } => Shape::cuboid(DVec3::new(2.0 * h.x, 2.0 * h.y, wide)),
        other => other,
    }
}

/// The parts of the tracks under the hull at `hull`.
fn tracks(hull: &Pose, on: &Crawling) -> Vec<Part> {
    let Crawling { run, radius, gauge, shoe, bottom, wheels, .. } = *on;
    Crawler { run, radius, gauge, shoe, bottom, wheels }.parts(hull, on.turned)
}

/// The shape and the paint of a part of a machine whose solver has only what it joins, `size` m.
fn built(what: Piece, size: DVec3) -> (Shape, Paint) {
    let round = Shape::Cylinder { radius: Meters::new(0.5 * size.y), half_length: Meters::new(0.5 * size.x) };
    match what {
        Piece::Painted => (Shape::cuboid(size), matt(palette::body(Material::STEEL.density.value()))),
        Piece::Soil(kind) => {
            let [r, g, b] = palette::soil(kind);
            let [r, g, b, _] = Color::srgb(r, g, b).to_srgba().to_u8_array();
            (Shape::cuboid(size), matt([r, g, b]))
        }
        Piece::Steel => (Shape::cuboid(size), matt([72, 76, 82])),
        Piece::Glass => (Shape::cuboid(size), matt([38, 52, 62])),
        Piece::Barrel => (round, matt([72, 76, 82])),
        Piece::Plunger => (round, Paint { rgb: [196, 200, 206], metal: true }),
    }
}

/// The tracks of the crawlers that are `moving` in `views`, and the parts of them that no body shows.
fn crawlers(views: &[View<'_>], moving: &[(usize, Moving)]) -> Vec<(Thing, Placed, What)> {
    let seen = || moving.iter().filter_map(|(n, m)| Some((views.get(*n)?, m)));
    let tracks = seen().flat_map(|(view, m)| {
        let parts = m.tracks.iter().filter_map(|on| Some(tracks(&view.world.pose(on.hull)?, on))).flatten();
        parts.map(|(mut at, shape, paint)| {
            at.position += view.aside;
            (at, What::Part(shape, paint))
        })
    });
    let parts = seen().flat_map(|(view, m)| {
        m.pieces.iter().map(|&(what, size, pose)| {
            let (shape, paint) = built(what, size);
            (Placed::at(pose.position + view.aside).turned(pose.rotation), What::Part(shape, paint))
        })
    });
    let tracks = tracks.enumerate().map(|(i, (at, what))| (Thing::Track(i), at, what));
    tracks.chain(parts.enumerate().map(|(i, (at, what))| (Thing::Built(i), at, what))).collect()
}

/// Draws the bench's bodies and props where it has them.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Thing>) {
    let speed = clock.relative_speed_f64();
    let mut round = lab.rig.round();
    // A lone wheelset is seen without the load on its boxes, and a bench's crawler without the box round its tracks
    // (`props::tracks` draws its hull): they would hide them. Bench 1's wheel is drawn whole by its props.
    let bare = alone(&round) || matches!(lab.rig, Rig::Crawl(_) | Rig::Tyre(_));
    let props = props::props(&lab.rig, speed);
    let views = lab.rig.views();
    // Bench 9's truck is drawn by `haul`, all but its rams, and bench 4's baler and sprayer by `yard`.
    let elsewhere = [crate::haul::own(&lab.rig), crate::yard::own(&lab.rig)].concat();
    round.retain(|(b, _)| !elsewhere.contains(b));
    let moving = lab.rig.moving();
    let crawling: Vec<(usize, &Crawling)> = moving.iter().flat_map(|(n, m)| m.tracks.iter().map(|t| (*n, t))).collect();
    // The hulls that their pieces show whole.
    let clad: Vec<(usize, BodyId)> = moving.iter().flat_map(|(n, m)| m.clad.iter().map(|b| (*n, *b))).collect();
    let painted = [lab.rig.painted(), crate::yard::painted(&lab.rig)].concat();
    let bodies = views.iter().enumerate().flat_map(|(n, view)| {
        let (round, crawling, painted, elsewhere, clad) = (&round, &crawling, &painted, &elsewhere, &clad);
        view.world.bodies().filter_map(move |body| {
            let (shape, material) = (view.world.shape(body)?, view.world.material(body)?);
            let kind = round.iter().find(|(b, _)| *b == body).map(|(_, kind)| *kind);
            let mut tracks = crawling.iter().filter(|(k, _)| *k == n).map(|(_, c)| c);
            // A crawler's sprockets are drawn as part of its tracks.
            let sprocket = tracks.clone().any(|c| c.sprockets.contains(&body));
            if sprocket
                || elsewhere.contains(&body)
                || clad.contains(&(n, body))
                || shape.volume().value() > DRAWN
                || (bare && kind.is_none())
            {
                return None;
            }
            let paint = painted.iter().find(|(b, _)| *b == body).map(|(_, rgb)| *rgb);
            let shape = tracks.find(|c| c.hull == body).map_or(shape, |c| slim(shape, c.between()));
            let (pose, rate) = (view.world.pose(body)?, view.world.velocity(body)?.1);
            // One made of several parts is drawn as those.
            if kind.is_none()
                && let Some(parts) = view.world.parts(body)
            {
                let paint = matt(paint.unwrap_or_else(|| palette::body(material.density.value())));
                let part = |(i, p): (usize, &kn_physics::Part)| {
                    let at = place(&pose.compose(&Pose::new(p.at, p.turn)), view.aside, DVec3::ZERO);
                    let at = at.whirling_about(rate, pose.position + view.aside);
                    (Thing::Part(n, body, i), at, What::Part(p.shape, paint))
                };
                return Some(parts.list().iter().enumerate().map(part).collect());
            }
            let place = place(&pose, view.aside, rate);
            let place = if kind.is_some() { place.turned(pose.rotation * axle(&shape)) } else { place };
            Some(vec![(Thing::Body(n, body), place, What::Body(kind, shape, material, paint, (n, body)))])
        })
    });
    let bodies = bodies.flatten();
    let bars = views.iter().enumerate().flat_map(|(n, view)| {
        round.iter().filter_map(move |&(body, kind)| {
            let rate = view.world.velocity(body)?.1;
            let share = seen(rate.length(), speed);
            let (pose, shape) = (view.world.pose(body)?, view.world.shape(body)?);
            let place = place(&pose, view.aside, rate).turned(pose.rotation * axle(&shape));
            Some((Thing::Bars(n, body), place.scaled(stands(kind, share)), What::Bars(kind, shape)))
        })
    });
    let pieces = props.iter().enumerate().map(|(n, p)| (Thing::Piece(n), p.place, What::Prop(p.form, Once(p.rgb))));
    cast.show(bodies.chain(bars).chain(pieces).chain(crawlers(&views, &moving)), |what, wardrobe| {
        let (kind, shape, material, paint, (n, body)) = match what {
            What::Prop(form, Once(rgb)) => return Some(form.dress(rgb, wardrobe)),
            What::Part(shape, paint) => return Some(wardrobe.plain(shape, paint)),
            What::Bars(kind, shape) => {
                let size = match kind {
                    Round::Wheelset => [1.6 * f32_of(RADIUS), 0.1],
                    Round::Tyre([radius, _]) => [1.3, 0.2].map(|x| x * f32_of(radius)),
                };
                let mesh = wardrobe.meshes.add(bars_mesh(size, kind.out()));
                return Some(Dress { mesh, ..wardrobe.plain(shape, matt(kind.paint())) });
            }
            What::Body(kind, shape, material, paint, at) => (kind, shape, material, paint, at),
        };
        let Some(kind) = kind else {
            let paint = matt(paint.unwrap_or_else(|| palette::body(material.density.value())));
            let cut = views.get(n).and_then(|v| {
                let pose = v.world.pose(body)?;
                let sets = || round.iter().filter(|(_, kind)| *kind == Round::Wheelset);
                let sets = || sets().filter_map(|(b, _)| v.world.pose(*b));
                // A wheelset has a wheel on either side.
                let rims = sets().flat_map(|p| [-0.75, 0.75].map(|z| (p.transform_point(DVec3::Z * z), RIM)));
                let tyres = round.iter().filter_map(|(b, kind)| match kind {
                    Round::Tyre(size) => Some((v.world.pose(*b)?.position, *size)),
                    Round::Wheelset => None,
                });
                let raised = arches::raised(&shape, &pose, sets().map(|p| p.position), RIM[0]);
                raised.or_else(|| arches::mesh(&shape, &pose, tyres.chain(rims)))
            });
            let plain = wardrobe.plain(shape, paint);
            return Some(match cut {
                Some(mesh) => Dress { mesh: wardrobe.meshes.add(mesh), ..plain },
                None => plain,
            });
        };
        let mesh = match kind {
            Round::Wheelset => wheelset_mesh(),
            Round::Tyre(size) => tyre_mesh(size.map(f32_of)),
        };
        Some(Dress { mesh: wardrobe.meshes.add(mesh), ..wardrobe.plain(shape, matt(kind.paint())) })
    });
    for (n, p) in props.iter().enumerate() {
        cast.paint(Thing::Piece(n), matt(p.rgb));
    }
}

/// `F` holds the camera to the scene's first machine or lets it go.
pub(crate) fn hold(keys: Res<ButtonInput<KeyCode>>, mut follow: ResMut<Follow>) {
    if keys.just_pressed(KeyCode::KeyF) {
        follow.on = !follow.on;
    }
}

/// Held, the camera is carried as far as the machine moved in the beat, so the machine stays where it was in the view.
pub(crate) fn carry(lab: Res<Lab>, mut follow: ResMut<Follow>, mut camera: Query<&mut Flyer>) {
    let now = lab.rig.subject();
    if follow.on
        && let (Some(from), Some(to), Ok(mut flyer)) = (follow.last, now, camera.single_mut())
    {
        flyer.carry(to - from);
    }
    follow.last = now;
}
