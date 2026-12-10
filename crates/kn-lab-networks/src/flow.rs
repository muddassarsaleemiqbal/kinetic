//! The lab's flow view: each conductor's flow tube (`kn-flowview`) set from its bench's flow each frame, its travel
//! the flow speed integrated over simulated time in the lab's step, so a particle drawn at two moments has moved
//! exactly the flow's distance; the flow or the solid tubes shown; and tubes whose ends ride moving bodies moved.

use std::time::Instant;

use bevy::prelude::*;
use kn_flowview::{FlowMaterial, heat_colour, tube};
use kn_math::DVec3;
use kn_shell::OverlayLines;
use kn_shell::draw::f32_of;

use super::bench::Lab;
use super::look::SolidTube;

/// A conductor's flow tube, seen in the flow view.
#[derive(Component)]
pub(super) struct FlowTube {
    pub(super) bench: usize,
    pub(super) wire: usize,
    pub(super) path: Vec<DVec3>,
    pub(super) material: Handle<FlowMaterial>,
}

/// Sets every conductor's pattern from its flow, shows the flow or the solid tubes, and moves the tubes whose
/// ends ride moving bodies.
pub(super) fn draw(
    lab: Res<Lab>,
    mut flows: Query<(&mut FlowTube, &Mesh3d, &mut Visibility), Without<SolidTube>>,
    mut solids: Query<(&mut SolidTube, &Mesh3d, &mut Visibility), Without<FlowTube>>,
    mut materials: ResMut<Assets<FlowMaterial>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut lines: ResMut<OverlayLines>,
) {
    let start = Instant::now();
    let shown = if lab.flow_view { Visibility::Inherited } else { Visibility::Hidden };
    let hidden = if lab.flow_view { Visibility::Hidden } else { Visibility::Inherited };
    let (mut count, mut triangles) = (0, 0);
    for (mut t, mesh, mut vis) in &mut flows {
        if *vis != shown {
            *vis = shown;
        }
        let Some(placed) = lab.benches.get(t.bench) else { continue };
        let Some(w) = placed.wires.get(t.wire) else { continue };
        if let Some(path) = moved(&lab, &w.path, &w.riders, &t.path) {
            meshes.insert(&mesh.0, tube::mesh(&path, w.radius * 1.35)).ok();
            t.path = path;
        }
        count += 1;
        triangles += tube::triangles(&t.path);
        if !lab.flow_view {
            continue;
        }
        let (Some(f), Some(&travel)) = (placed.flows.get(t.wire), placed.travel.get(t.wire)) else { continue };
        let Some(mut m) = materials.get_mut(&t.material) else { continue };
        let hot = f32_of(((f.heat - 303.15) / 40.0).clamp(0.0, 0.8));
        let heat = heat_colour(f.heat).to_linear();
        m.show(
            f32_of(travel % 1000.0),
            f32_of(f.bright),
            f32_of(f.overload),
            Vec4::new(heat.red, heat.green, heat.blue, hot),
        );
    }
    for (mut t, mesh, mut vis) in &mut solids {
        if *vis != hidden {
            *vis = hidden;
        }
        let Some(w) = lab.benches.get(t.bench).and_then(|b| b.wires.get(t.wire)) else { continue };
        if let Some(path) = moved(&lab, &w.path, &w.riders, &t.path) {
            meshes.insert(&mesh.0, tube::mesh(&path, w.radius)).ok();
            t.path = path;
        }
    }
    if lab.flow_view {
        let ms = start.elapsed().as_secs_f64() * 1e3;
        lines.0.insert("networks flow", format!("flow view {count} conductors, {triangles} triangles, {ms:.3} ms CPU"));
    } else {
        lines.0.remove("networks flow");
    }
}

/// The path with its riding points where their bodies now are, if any moved more than a millimetre.
fn moved(
    lab: &Lab,
    path: &[DVec3],
    riders: &[(usize, kn_physics::BodyId, DVec3)],
    drawn: &[DVec3],
) -> Option<Vec<DVec3>> {
    if riders.is_empty() {
        return None;
    }
    let mut now = path.to_vec();
    for &(i, body, local) in riders {
        if let (Some(p), Some(pose)) = (now.get_mut(i), lab.world.pose(body)) {
            *p = pose.transform_point(local);
        }
    }
    let far = now.iter().zip(drawn).any(|(a, b)| (*a - *b).length() > 1e-3);
    far.then_some(now)
}
