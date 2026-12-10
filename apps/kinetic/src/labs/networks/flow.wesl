// The flow view's pattern on a conductor's tube. The tube's u coordinate is arc length in metres; the pattern
// is shifted by the conductor's travel (its flow speed integrated over simulated time, from the solver), so a
// dash or particle moves exactly as far as the flow did. Cables show dashes, liquids particles scattered round
// the tube. Where one cycle of the pattern covers less than a few pixels it fades to its mean (distance LOD).

import bevy_pbr::render::forward_io::VertexOutput;

struct FlowParams {
    pulse: vec4<f32>,
    heat: vec4<f32>,
    travel: f32,
    spacing: f32,
    bright: f32,
    overload: f32,
    mode: u32,
    phase: f32,
    alpha: f32,
    pad: f32,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(0) var<uniform> flow: FlowParams;

fn hash(x: f32) -> f32 {
    return fract(sin(x * 12.9898) * 43758.5453);
}

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let cycles = (in.uv.x - flow.travel) / flow.spacing + flow.phase;
    var shape: f32;
    if flow.mode == 0u {
        // A dash a third of the spacing long, its front edge sharp so the direction reads.
        let u = fract(cycles);
        shape = smoothstep(0.0, 0.25, u) * (1.0 - smoothstep(0.33, 0.36, u));
    } else {
        // Particles: in each of six lanes round the tube, one per spacing at a scattered place.
        let lane = floor(in.uv.y * 6.0);
        let c = cycles + hash(lane + 1.0);
        let u = fract(c);
        let across = fract(in.uv.y * 6.0) - 0.5;
        let d = length(vec2<f32>((u - 0.5) * 2.2, across * 1.4));
        shape = 1.0 - smoothstep(0.25, 0.42, d);
    }
    // Distance LOD: fade to the pattern's mean where a cycle spans fewer than about four pixels.
    let per_pixel = fwidth(in.uv.x) / flow.spacing;
    let lod = clamp(2.0 - per_pixel * 8.0, 0.0, 1.0);
    let mean = select(0.3, 0.2, flow.mode == 1u);
    let p = mix(mean, shape, lod) * (0.15 + 0.85 * flow.bright);
    var colour = flow.pulse.rgb * (0.25 + 1.75 * p);
    // Overload: the conductor glows orange-white.
    colour = mix(colour, vec3<f32>(1.6, 0.6, 0.15), flow.overload * 0.85);
    // The heat overlay: the conductor's temperature as a tint.
    colour = mix(colour, flow.heat.rgb * 1.5, flow.heat.a);
    let a = clamp(flow.alpha * (0.35 + 0.65 * p) + flow.overload * 0.5, 0.0, 1.0);
    return vec4<f32>(colour, a);
}
