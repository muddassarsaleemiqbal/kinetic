//! The rails a scene runs on, drawn along the network's own centrelines: two rail heads and a ballast bed under them,
//! laid once when the bench is built, with the level land about them, and on bench 5 the leaves on their heads.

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
/// A rail head's width and height, and half the bed's width, m.
const RAIL: (f64, f64) = (0.07, 0.16);
const BED: f64 = 1.6;
/// A check rail's width, and between two cross-sections along it, m.
const CHECK: f64 = 0.04;
const CHECKED: f64 = 0.25;
/// The level land's side, m.
const LAND: f32 = 14e3;

/// A strip's points between two stations of `edge`: at each cross-section, a `pitch` apart, the pair of sides across the
/// track that `sides` gives there, `height` over the rails' top.
fn strip(
    edge: &Edge,
    ([from, to], pitch): ([f64; 2], f64),
    height: f64,
    sides: impl Fn(f64) -> [f64; 2],
) -> (Vec<[f32; 3]>, Vec<u32>) {
    let (mut points, mut triangles, mut at, mut n) = (Vec::new(), Vec::new(), from, 0u32);
    loop {
        let f = edge.frame(Meters::new(at));
        let origin = DVec3::from(f.position.map(Meters::value));
        let (across, up) = (DVec3::from(f.lateral), DVec3::from(f.up));
        for side in sides(at) {
            points.push((origin + across * side + up * height).as_vec3().to_array());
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

/// Every strip of `network`: whether it is a rail (or the bed), its points and its triangles. A rail breaks across a
/// frog's gap, and the check rails lie inside theirs.
pub(crate) fn strips(network: &Network) -> Vec<(bool, Vec<[f32; 3]>, Vec<u32>)> {
    let mut out = Vec::new();
    for (id, edge) in (0..).map_while(|n| Some((EdgeId(n), network.edge(EdgeId(n))?))) {
        let (length, half) = (edge.length().value(), 0.5 * edge.frame(Meters::new(0.0)).gauge.value());
        for side in [Side::Inner, Side::Outer] {
            let mut from = 0.0;
            let gaps = network.crossings().iter().filter(|c| c.edge == id && c.side == side);
            for to in gaps.flat_map(|c| [c.from, c.to]).map(Meters::value).chain([length]).collect::<Vec<_>>().chunks(2)
            {
                let [until, ..] = to else { continue };
                let (p, t) =
                    strip(edge, ([from, *until], PITCH), 0.0, |_| [sign(side) * half, sign(side) * (half + RAIL.0)]);
                out.push((true, p, t));
                from = to.get(1).copied().unwrap_or(length);
            }
        }
        for check in network.checks().iter().filter(|c| c.edge == id) {
            let sides = |at: f64| {
                let face = half - check.gap_at(Meters::new(at)).value();
                [sign(check.side) * face, sign(check.side) * (face - CHECK)]
            };
            let (p, t) = strip(edge, ([check.from.value(), check.to.value()], CHECKED), 0.0, sides);
            out.push((true, p, t));
        }
        let (p, t) = strip(edge, ([0.0, length], PITCH), -RAIL.1, |_| [-BED, BED]);
        out.push((false, p, t));
    }
    out
}

/// Lays the rails of a bench just built.
pub(crate) fn draw(mut commands: Commands, lab: Res<Lab>, mut wardrobe: Wardrobe) {
    let Some(network) = lab.rig.rails() else { return };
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
    for (rail, points, triangles) in strips(network) {
        let material = if rail { steel.clone() } else { stone.clone() };
        commands.spawn((
            Laid,
            Mesh3d(wardrobe.meshes.add(flat_mesh(points, triangles))),
            MeshMaterial3d(material),
            level,
        ));
    }
    let land = wardrobe.paint(matt([112, 128, 84]));
    commands.spawn((
        Laid,
        Mesh3d(wardrobe.meshes.add(Cuboid::new(LAND, 0.02, LAND))),
        MeshMaterial3d(land),
        Placed::at(DVec3::new(0.0, -RAIL.1 - 0.02, 0.0)),
    ));
    let Rig::Railway(railway) = &lab.rig else { return };
    let Some([from, to]) = railway.leaves() else { return };
    // Their track is straight along `x` from the origin.
    let (film, half) = (wardrobe.paint(matt([58, 40, 26])), 0.5 * 1.435 + 0.5 * RAIL.0);
    let size = Vec3::new(f32_of(to - from), 0.004, f32_of(RAIL.0));
    for side in [half, -half] {
        commands.spawn((
            Laid,
            Mesh3d(wardrobe.meshes.add(Cuboid::from_size(size))),
            MeshMaterial3d(film.clone()),
            Placed::at(DVec3::new(0.5 * (from + to), 0.004, side)),
        ));
    }
}
