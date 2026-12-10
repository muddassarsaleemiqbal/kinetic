//! The flow view's material: a tube whose pattern travels by the conductor's own flow (`flow.wesl`), coloured by
//! what it carries, brightened by its voltage or pressure, glowing past its rating and tinted by its temperature.
//!
//! The pattern is procedural on the tube, so a conductor of any length costs one draw and no per-particle
//! instances; its travel is the flow speed integrated over simulated time in the lab's step, so a particle
//! drawn at two moments has moved exactly the flow's distance.

use std::time::Instant;

use bevy::asset::embedded_asset;
use bevy::pbr::{Material, MaterialPlugin};
use bevy::prelude::*;
use bevy::render::render_resource::{AsBindGroup, ShaderType};
use bevy::shader::ShaderRef;
use kn_math::DVec3;

use super::bench::Lab;
use super::kit::Carrier;
use super::look::{SolidTube, heat_colour};
use super::tube;
use crate::labs::draw::f32_of;
use crate::overlay::OverlayLines;

/// The shader's parameters.
#[derive(Clone, Copy, Debug, Default, ShaderType)]
pub(super) struct FlowParams {
    pulse: Vec4,
    heat: Vec4,
    travel: f32,
    spacing: f32,
    bright: f32,
    overload: f32,
    mode: u32,
    phase: f32,
    alpha: f32,
    pad: f32,
}

/// The flow view's material for one conductor.
#[derive(Asset, TypePath, AsBindGroup, Clone, Debug)]
pub(super) struct FlowMaterial {
    #[uniform(0)]
    params: FlowParams,
}

impl FlowMaterial {
    /// The material for a conductor carrying `carrier`, its pattern offset by `phase` of a cycle.
    pub(super) fn new(carrier: Carrier, phase: f32) -> Self {
        let liquid = carrier.liquid();
        let params = FlowParams {
            pulse: pulse(carrier),
            spacing: if liquid { 0.08 } else { 0.25 },
            mode: u32::from(liquid),
            phase,
            alpha: 0.95,
            ..FlowParams::default()
        };
        Self { params }
    }
}

impl Material for FlowMaterial {
    fn fragment_shader() -> ShaderRef {
        "embedded://kinetic/labs/networks/flow.wesl".into()
    }

    fn alpha_mode(&self) -> AlphaMode {
        AlphaMode::Blend
    }
}

/// Registers the material and its shader.
pub(super) fn register(app: &mut App) {
    embedded_asset!(app, "flow.wesl");
    app.add_plugins(MaterialPlugin::<FlowMaterial>::default());
}

/// A conductor's flow tube, seen in the flow view.
#[derive(Component)]
pub(super) struct FlowTube {
    pub(super) bench: usize,
    pub(super) wire: usize,
    pub(super) path: Vec<DVec3>,
    pub(super) material: Handle<FlowMaterial>,
}

/// The pattern's colour for what a conductor carries: DC by voltage class (12–48 V amber, 480 V violet); AC by
/// phase (L1 brown, L2 white for black, L3 grey-blue, N blue); oil gold, diesel red, coolant green.
fn pulse(c: Carrier) -> Vec4 {
    let rgb = match c {
        Carrier::DcLow => [1.0, 0.68, 0.12],
        Carrier::DcHigh => [0.72, 0.35, 1.0],
        Carrier::Ac(0) => [0.95, 0.5, 0.18],
        Carrier::Ac(1) => [0.92, 0.92, 0.92],
        Carrier::Ac(2) => [0.55, 0.72, 0.88],
        Carrier::Ac(_) => [0.25, 0.45, 1.0],
        Carrier::Oil => [1.0, 0.8, 0.2],
        Carrier::Diesel => [1.0, 0.28, 0.32],
        Carrier::Coolant => [0.3, 1.0, 0.45],
    };
    Vec4::new(rgb[0], rgb[1], rgb[2], 1.0)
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
        let p = &mut m.params;
        p.travel = f32_of(travel % 1000.0);
        p.bright = f32_of(f.bright);
        p.overload = f32_of(f.overload);
        p.heat = Vec4::new(heat.red, heat.green, heat.blue, hot);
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
