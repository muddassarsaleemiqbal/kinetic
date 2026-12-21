//! The rails a scene runs on, drawn along the network's own centrelines: two rail heads and a ballast bed under them,
//! laid once when the bench is built.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_rail_network::{Edge, EdgeId, Network};
use kn_shell::draw::flat_mesh;
use kn_units::Meters;

use crate::look::{Drawn, Looks};
use crate::sim::{Lab, Rig};

/// Between two cross-sections along the track, m.
const PITCH: f64 = 4.0;
/// A rail head's width and height, and half the bed's width, m.
const RAIL: (f64, f64) = (0.07, 0.16);
const BED: f64 = 1.6;

/// A strip's points: at each cross-section, `from` and `to` across the track and `height` over the rails' top.
fn strip(edge: &Edge, (from, to): (f64, f64), height: f64) -> (Vec<[f32; 3]>, Vec<u32>) {
    let length = edge.length().value();
    let (mut points, mut triangles, mut at, mut n) = (Vec::new(), Vec::new(), 0.0, 0u32);
    loop {
        let f = edge.frame(Meters::new(at));
        let origin = DVec3::from(f.position.map(Meters::value));
        let (across, up) = (DVec3::from(f.lateral), DVec3::from(f.up));
        for side in [from, to] {
            points.push((origin + across * side + up * height).as_vec3().to_array());
        }
        if n > 0 {
            let a = 2 * (n - 1);
            triangles.extend([a, a + 1, a + 2, a + 1, a + 3, a + 2]);
        }
        n += 1;
        if at >= length {
            break;
        }
        at = (at + PITCH).min(length);
    }
    (points, triangles)
}

/// Every strip of `network`: whether it is a rail (or the bed), its points and its triangles.
pub(crate) fn strips(network: &Network) -> Vec<(bool, Vec<[f32; 3]>, Vec<u32>)> {
    let mut out = Vec::new();
    for edge in (0..).map_while(|n| network.edge(EdgeId(n))) {
        let half = 0.5 * edge.frame(Meters::new(0.0)).gauge.value();
        for side in [1.0, -1.0] {
            let (p, t) = strip(edge, (side * half, side * (half + RAIL.0)), 0.0);
            out.push((true, p, t));
        }
        let (p, t) = strip(edge, (-BED, BED), -RAIL.1);
        out.push((false, p, t));
    }
    out
}

/// Lays the rails of a bench just built.
pub(crate) fn draw(
    mut commands: Commands,
    lab: Res<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if lab.drawn {
        return;
    }
    let Rig::Monster(m) = &lab.rig else { return };
    let Some(network) = m.rails() else { return };
    // Both faces are drawn: a strip has no thickness.
    let mut both = |rgb: [u8; 3]| {
        let h = looks.material(&mut materials, rgb);
        if let Some(mut m) = materials.get_mut(&h) {
            m.cull_mode = None;
            m.double_sided = true;
        }
        h
    };
    let (steel, stone) = (both([176, 180, 186]), both([116, 110, 102]));
    for (rail, points, triangles) in strips(network) {
        let material = if rail { steel.clone() } else { stone.clone() };
        commands.spawn((Drawn(None), Mesh3d(meshes.add(flat_mesh(points, triangles))), MeshMaterial3d(material)));
    }
}
