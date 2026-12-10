//! The flow view's material: a tube whose pattern travels by the conductor's own flow (`flow.wesl`), coloured by
//! what it carries, brightened by its voltage or pressure, glowing past its rating and tinted by its temperature.
//!
//! The pattern is procedural on the tube, so a conductor of any length costs one draw and no per-particle
//! instances; its travel is the flow speed integrated over simulated time in the lab's step, so a particle
//! drawn at two moments has moved exactly the flow's distance.

use bevy::pbr::Material;
use bevy::prelude::*;
use bevy::render::render_resource::{AsBindGroup, ShaderType};
use bevy::shader::ShaderRef;

use crate::Carrier;

/// The shader's parameters.
#[derive(Clone, Copy, Debug, Default, ShaderType)]
struct FlowParams {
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
pub struct FlowMaterial {
    #[uniform(0)]
    params: FlowParams,
}

impl FlowMaterial {
    /// The material for a conductor carrying `carrier`, its pattern offset by `phase` of a cycle.
    #[must_use]
    pub fn new(carrier: Carrier, phase: f32) -> Self {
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

    /// This frame's flow: how far the pattern has travelled (m), its brightness (0 to 1, the voltage or
    /// pressure), its glow past the rating (0 to 1), and the temperature tint (linear colour, its strength in
    /// alpha).
    pub fn show(&mut self, travel: f32, bright: f32, overload: f32, heat: Vec4) {
        let p = &mut self.params;
        p.travel = travel;
        p.bright = bright;
        p.overload = overload;
        p.heat = heat;
    }
}

impl Material for FlowMaterial {
    fn fragment_shader() -> ShaderRef {
        "embedded://kn_flowview/flow.wesl".into()
    }

    fn alpha_mode(&self) -> AlphaMode {
        AlphaMode::Blend
    }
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
