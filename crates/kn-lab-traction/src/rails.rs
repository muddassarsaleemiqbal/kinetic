//! The rails a scene runs on, drawn along the network's own centrelines: two rail heads and a ballast bed under them,
//! laid when the bench is built and again wherever a hot track moves, with the level land about them, and on bench 5 the leaves on their heads.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_rail_network::{Edge, EdgeId, Network, Side};
use kn_shell::draw::{f32_of, flat_mesh};
use kn_shell::{Placed, Wardrobe};
use kn_units::Meters;

use crate::look::{Laid, matt};
use crate::sim::{Lab, Rig};

/// Between two cross-sections along the track, m.
const PITCH: f64 = 4.0;
/// The same where the track has gone off its line, and how far it goes before it is drawn again, m.
const SLEWED: f64 = 0.6;
const MOVED: f64 = 2e-3;
/// A rail head's width and height, and half the bed's width, m.
const RAIL: (f64, f64) = (0.07, 0.16);
const BED: f64 = 1.6;
/// A check rail's width, and between two cross-sections along it, m.
const CHECK: f64 = 0.04;
const CHECKED: f64 = 0.25;
/// How far a line falls before the land falls with it, m, and between two cross-sections of that land, m: a vertical curve of 20 km bends 4 mm
/// between two, and the bed lies 10 over it.
const DROPS: f64 = 0.5;
const LANDS: f64 = 25.0;
/// The level land's side, m.
const LAND: f32 = 14e3;

/// A strip's points between two stations of `edge`, and its triangles, which face up: at each cross-section, a `pitch` apart, the pair of sides across the
/// track that `sides` gives there, `height` over the rails' top.
fn strip(
    (edge, off): (&Edge, impl Fn(f64) -> f64),
    ([from, to], pitch): ([f64; 2], f64),
    height: f64,
    sides: impl Fn(f64) -> [f64; 2],
) -> (Vec<[f32; 3]>, Vec<u32>) {
    let (mut points, mut triangles, mut at, mut n) = (Vec::new(), Vec::new(), from, 0u32);
    loop {
        let f = edge.frame(Meters::new(at));
        let origin = DVec3::from(f.position.map(Meters::value));
        let (across, up) = (DVec3::from(f.lateral), DVec3::from(f.up));
        let gone = off(at);
        // One way round, so that every strip faces up.
        let mut pair = sides(at);
        pair.sort_by(f64::total_cmp);
        if across.cross(DVec3::from(f.tangent)).dot(up) < 0.0 {
            pair.reverse();
        }
        for side in pair {
            points.push((origin + across * (side + gone) + up * height).as_vec3().to_array());
        }
        if n > 0 {
            let a = 2 * (n - 1);
            triangles.extend([a, a + 1, a + 2, a + 1, a + 3, a + 2]);
        }
        n += 1;
        if at >= to {
            break;
        }
        at = (at + pitch).min(to);
    }
    (points, triangles)
}

/// A rail's side as a sign across the track.
const fn sign(side: Side) -> f64 {
    match side {
        Side::Inner => 1.0,
        Side::Outer => -1.0,
    }
}

/// Every strip of `network`, where the track has gone: whether it is a rail (or the bed), its points and its triangles. A rail breaks across a
/// frog's gap, and the check rails lie inside theirs.
pub(crate) fn strips(network: &Network) -> Vec<(bool, Vec<[f32; 3]>, Vec<u32>)> {
    let mut out = Vec::new();
    for (id, edge) in (0..).map_while(|n| Some((EdgeId(n), network.edge(EdgeId(n))?))) {
        let off = |at: f64| network.slewed(id, Meters::new(at)).map_or(0.0, Meters::value);
        let pitch = if network.slewed(id, Meters::ZERO).is_some() { SLEWED } else { PITCH };
        let (length, half) = (edge.length().value(), 0.5 * edge.frame(Meters::new(0.0)).gauge.value());
        for side in [Side::Inner, Side::Outer] {
            let mut from = 0.0;
            let gaps = network.crossings().iter().filter(|c| c.edge == id && c.side == side);
            for to in gaps.flat_map(|c| [c.from, c.to]).map(Meters::value).chain([length]).collect::<Vec<_>>().chunks(2)
            {
                let [until, ..] = to else { continue };
                let (p, t) = strip((edge, off), ([from, *until], pitch), 0.0, |_| {
                    [sign(side) * half, sign(side) * (half + RAIL.0)]
                });
                out.push((true, p, t));
                from = to.get(1).copied().unwrap_or(length);
            }
        }
        for check in network.checks().iter().filter(|c| c.edge == id) {
            let sides = |at: f64| {
                let face = half - check.gap_at(Meters::new(at)).value();
                [sign(check.side) * face, sign(check.side) * (face - CHECK)]
            };
            let (p, t) = strip((edge, off), ([check.from.value(), check.to.value()], CHECKED), 0.0, sides);
            out.push((true, p, t));
        }
        let (p, t) = strip((edge, off), ([0.0, length], pitch), -RAIL.1, |_| [-BED, BED]);
        out.push((false, p, t));
    }
    out
}

/// The land beside the lines of `network` that fall from its level, as wide as the level land and as far under them, and where along `x` the
/// first of them starts to, where the level land ends. Such a line runs along `x` (the train's run-out).
fn falling(network: &Network) -> (Vec<Mesh>, f32) {
    let (mut out, mut ends) = (Vec::new(), f32::INFINITY);
    let half = 0.5 * f64::from(LAND);
    for edge in (0..).map_while(|n| network.edge(EdgeId(n))) {
        let last = edge.frame(edge.length()).position;
        if last.map(Meters::value)[1] < -DROPS {
            let far = ([0.0, edge.length().value()], LANDS);
            let (points, triangles) = strip((edge, |_| 0.0), far, -RAIL.1 - 0.01, |_| [-half, half]);
            out.push(flat_mesh(points, triangles));
            ends = ends.min(f32_of(edge.frame(Meters::ZERO).position.map(Meters::value)[0]));
        }
    }
    (out, ends)
}

/// A strip of track, laid again as it moves.
#[derive(Component)]
pub(crate) struct Strip;

/// Lays a hot track again where it has gone since it was last laid.
pub(crate) fn follow(
    (mut commands, lab, mut wardrobe): (Commands, Res<Lab>, Wardrobe),
    laid: Query<Entity, With<Strip>>,
    mut drawn: Local<f64>,
) {
    let Rig::Railway(railway) = &lab.rig else { return };
    let Some(gone) = railway.slewed() else { return };
    if (gone - *drawn).abs() < MOVED {
        return;
    }
    *drawn = gone;
    for strip in &laid {
        commands.entity(strip).despawn();
    }
    lay(&mut commands, railway.rails(), &mut wardrobe);
}

/// Lays `network`'s strips.
fn lay(commands: &mut Commands, network: &Network, wardrobe: &mut Wardrobe) {
    // Both faces are drawn: a strip has no thickness.
    let mut both = |rgb: [u8; 3]| {
        let h = wardrobe.paint(matt(rgb));
        if let Some(mut m) = wardrobe.materials.get_mut(&h) {
            m.cull_mode = None;
            m.double_sided = true;
        }
        h
    };
    let (steel, stone) = (both([176, 180, 186]), both([116, 110, 102]));
    let level = Placed::at(DVec3::ZERO);
    // A rail whose last gap ends where its line does has no length left to lay.
    for (rail, points, triangles) in strips(network).into_iter().filter(|(.., t)| !t.is_empty()) {
        let material = if rail { steel.clone() } else { stone.clone() };
        commands.spawn((
            (Laid, Strip),
            Mesh3d(wardrobe.meshes.add(flat_mesh(points, triangles))),
            MeshMaterial3d(material),
            level,
        ));
    }
}

/// The leaves on a rail's head for `long` m along `x`: their top alone, for the under side of a sheet lay in one plane with the lowest flat of a
/// wheel's rim.
pub(crate) fn leaves_mesh(long: f32) -> Mesh {
    Plane3d::default().mesh().size(long, f32_of(RAIL.0)).build()
}

/// Lays the rails of a bench just built.
pub(crate) fn draw(mut commands: Commands, lab: Res<Lab>, mut wardrobe: Wardrobe) {
    let Some(network) = lab.rig.rails() else { return };
    lay(&mut commands, network, &mut wardrobe);
    let land = wardrobe.paint(matt([112, 128, 84]));
    // Where a line falls away the land falls with it, or the track would run on under the ground.
    let (falls, ends) = falling(network);
    for mesh in falls {
        let mesh = Mesh3d(wardrobe.meshes.add(mesh));
        commands.spawn((Laid, mesh, MeshMaterial3d(land.clone()), Placed::at(DVec3::ZERO)));
    }
    let long = 0.5 * LAND + ends.min(0.5 * LAND);
    commands.spawn((
        Laid,
        Mesh3d(wardrobe.meshes.add(Cuboid::new(long, 0.02, LAND))),
        MeshMaterial3d(land),
        Placed::at(DVec3::new(f64::from(0.5 * (long - LAND)), -RAIL.1 - 0.02, 0.0)),
    ));
    let Rig::Railway(railway) = &lab.rig else { return };
    let Some([from, to]) = railway.leaves() else { return };
    // Their track is straight along `x` from the origin.
    let (film, half) = (wardrobe.paint(matt([58, 40, 26])), 0.5 * 1.435 + 0.5 * RAIL.0);
    for side in [half, -half] {
        commands.spawn((
            Laid,
            Mesh3d(wardrobe.meshes.add(leaves_mesh(f32_of(to - from)))),
            MeshMaterial3d(film.clone()),
            Placed::at(DVec3::new(0.5 * (from + to), 0.004, side)),
        ));
    }
}
