//! Drawing the benches: every prop at its body's pose from the last step, levers at their switch's state, lamps
//! and flames lit by the solver's glow, gauges' needles at the solver's values, and the cables and hoses as tubes
//! (their flow patterns are `flow`'s). The flow view turns every body translucent.

use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{Shape, World};

use super::bench::Lab;
use super::flow::{FlowMaterial, FlowTube};
use super::kit::{Carrier, Gauge, Motion, Paint, Prop, colour};
use super::tube;
use crate::labs::camera::Flyer;
use crate::labs::draw::{f32_of, shape_mesh};

/// Something the lab drew, of the lab's generation `0`.
#[derive(Component)]
pub(super) struct Drawn;

/// A drawn prop: bench and prop index, and its own material.
#[derive(Component)]
pub(super) struct PropView {
    bench: usize,
    prop: usize,
    material: Handle<StandardMaterial>,
}

/// A gauge's needle.
#[derive(Component)]
pub(super) struct Needle {
    bench: usize,
    gauge: usize,
}

/// A conductor's solid tube, seen in the normal view.
#[derive(Component)]
pub(super) struct SolidTube {
    pub(super) bench: usize,
    pub(super) wire: usize,
    pub(super) path: Vec<DVec3>,
}

/// The generation drawn so far.
#[derive(Default)]
pub(super) struct DrawnGeneration(Option<u32>);

/// The camera, standing in front of the first bench.
pub(super) fn spawn_camera(mut commands: Commands, lab: Res<Lab>) {
    let centre = lab.benches.first().map_or(Vec3::ZERO, |b| b.centre.as_vec3());
    let mut flyer = Flyer::default();
    let mut t = Transform::default();
    flyer.aim(&mut t, centre + Vec3::new(0.0, 1.8, 2.6), centre + Vec3::new(0.0, 0.9, 0.0));
    commands.spawn((Camera3d::default(), flyer, t));
}

/// The sun, the sky and the ground's surface.
pub(super) fn spawn_light(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.spawn((
        DirectionalLight { illuminance: 15_000.0, shadow_maps_enabled: true, ..default() },
        Transform::from_xyz(8.0, 14.0, 9.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.insert_resource(GlobalAmbientLight { brightness: 400.0, ..default() });
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(200.0, 200.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.46, 0.46, 0.44),
            perceptual_roughness: 0.95,
            ..default()
        })),
    ));
}

/// Draws every bench afresh when the lab starts or is reset.
pub(super) fn respawn(
    mut commands: Commands,
    lab: Res<Lab>,
    mut seen: Local<DrawnGeneration>,
    drawn: Query<Entity, With<Drawn>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut flows: ResMut<Assets<FlowMaterial>>,
) {
    if seen.0 == Some(lab.generation) {
        return;
    }
    seen.0 = Some(lab.generation);
    for e in &drawn {
        commands.entity(e).despawn();
    }
    let mut cache: Vec<(Shape, Handle<Mesh>)> = Vec::new();
    for (bench, placed) in lab.benches.iter().enumerate() {
        for (prop, p) in placed.props.iter().enumerate() {
            let mesh = match cache.iter().find(|(s, _)| *s == p.shape) {
                Some((_, h)) => h.clone(),
                None => {
                    let h = meshes.add(shape_mesh(p.shape));
                    cache.push((p.shape, h.clone()));
                    h
                }
            };
            let material = materials.add(paint(p.paint));
            let t = transform(&lab.world, p, None);
            commands.spawn((
                Drawn,
                PropView { bench, prop, material: material.clone() },
                Mesh3d(mesh),
                MeshMaterial3d(material),
                t,
            ));
        }
        for (gauge, d) in placed.gauges.iter().enumerate() {
            spawn_gauge(&mut commands, &mut meshes, &mut materials, d, Needle { bench, gauge });
            super::legend::spawn(&mut commands, bench, gauge, d.legend);
        }
        for (wire, w) in placed.wires.iter().enumerate() {
            let path = w.path.clone();
            let solid = meshes.add(tube::mesh(&path, w.radius));
            let sheath = materials.add(StandardMaterial {
                base_color: sheath(w.carrier),
                perceptual_roughness: 0.6,
                ..default()
            });
            commands.spawn((
                Drawn,
                SolidTube { bench, wire, path: path.clone() },
                Mesh3d(solid),
                MeshMaterial3d(sheath),
            ));
            let glow = meshes.add(tube::mesh(&path, w.radius * 1.35));
            let material = flows.add(FlowMaterial::new(w.carrier, w.phase));
            commands.spawn((
                Drawn,
                FlowTube { bench, wire, path, material: material.clone() },
                Mesh3d(glow),
                MeshMaterial3d(material),
                Visibility::Hidden,
            ));
        }
    }
}

/// A gauge: a bezel, a white face with ticks, and a red needle.
fn spawn_gauge(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    d: &Gauge,
    needle: Needle,
) {
    let r = f32_of(d.radius);
    let base = face_rotation(d.facing);
    let at = d.at.as_vec3();
    let n = d.facing.as_vec3().normalize_or(Vec3::Z);
    let bezel = meshes.add(Cylinder::new(r * 1.12, 0.012).mesh().resolution(40).build());
    let face = meshes.add(Cylinder::new(r, 0.004).mesh().resolution(40).build());
    let up = base * Quat::from_rotation_x(core::f32::consts::FRAC_PI_2);
    let dark = materials.add(StandardMaterial { base_color: Color::srgb(0.08, 0.08, 0.09), ..default() });
    let white = materials.add(StandardMaterial { base_color: Color::srgb(0.95, 0.95, 0.92), unlit: true, ..default() });
    commands.spawn((
        Drawn,
        Mesh3d(bezel),
        MeshMaterial3d(dark.clone()),
        Transform::from_translation(at).with_rotation(up),
    ));
    commands.spawn((
        Drawn,
        Mesh3d(face),
        MeshMaterial3d(white),
        Transform::from_translation(at + n * 0.007).with_rotation(up),
    ));
    // Ticks at every tenth of the scale, from -135° to +135°.
    let tick = meshes.add(Cuboid::new(0.004 * r / 0.09, 0.14 * r, 0.002).mesh().build().translated_by(Vec3::new(
        0.0,
        0.8 * r,
        0.0,
    )));
    for k in 0..=10u8 {
        let phi = dial(f64::from(k) / 10.0);
        let rot = Quat::from_axis_angle(n, phi) * base;
        commands.spawn((
            Drawn,
            Mesh3d(tick.clone()),
            MeshMaterial3d(dark.clone()),
            Transform::from_translation(at + n * 0.0095).with_rotation(rot),
        ));
    }
    let red = materials.add(StandardMaterial { base_color: Color::srgb(0.85, 0.08, 0.05), unlit: true, ..default() });
    let pointer = meshes.add(Cuboid::new(0.006 * r / 0.09, 0.85 * r, 0.002).mesh().build().translated_by(Vec3::new(
        0.0,
        0.38 * r,
        0.0,
    )));
    commands.spawn((
        Drawn,
        needle,
        Mesh3d(pointer),
        MeshMaterial3d(red),
        Transform::from_translation(at + n * 0.012).with_rotation(base),
    ));
}

/// The rotation that stands a dial's face (local y up, local z out) facing `facing`.
fn face_rotation(facing: DVec3) -> Quat {
    let n = facing.as_vec3().normalize_or(Vec3::Z);
    Transform::default().looking_to(-n, Vec3::Y).rotation
}

/// A needle's angle for a value of 0 to 1 of full scale: from 135° left of up to 135° right of it.
fn dial(value: f64) -> f32 {
    let v = f32_of(value.clamp(-0.02, 1.02));
    (135.0 - 270.0 * v).to_radians()
}

/// A paint's material.
fn paint(p: Paint) -> StandardMaterial {
    match p {
        Paint::Rgb(rgb, metal) => StandardMaterial {
            base_color: colour(rgb),
            perceptual_roughness: if metal { 0.4 } else { 0.8 },
            metallic: if metal { 0.7 } else { 0.0 },
            ..default()
        },
        Paint::Glow(_, rgb) => {
            StandardMaterial { base_color: colour(rgb).with_alpha(1.0), perceptual_roughness: 0.2, ..default() }
        }
        Paint::Fuse(_, rgb) | Paint::Heat(_, rgb) => {
            StandardMaterial { base_color: colour(rgb), perceptual_roughness: 0.5, ..default() }
        }
    }
}

/// A conductor's sheath colour: cables by their system's colours (IEC 60445 for three-phase), hoses black
/// rubber, coolant hose green-striped black.
fn sheath(c: Carrier) -> Color {
    match c {
        Carrier::DcLow => Color::srgb(0.55, 0.08, 0.06),
        Carrier::DcHigh => Color::srgb(0.9, 0.4, 0.05),
        Carrier::Ac(0) => Color::srgb(0.4, 0.22, 0.1),
        Carrier::Ac(1) => Color::srgb(0.06, 0.06, 0.06),
        Carrier::Ac(2) => Color::srgb(0.45, 0.45, 0.47),
        Carrier::Ac(_) => Color::srgb(0.1, 0.25, 0.7),
        Carrier::Oil | Carrier::Diesel => Color::srgb(0.07, 0.07, 0.07),
        Carrier::Coolant => Color::srgb(0.1, 0.16, 0.1),
    }
}

/// A prop's transform: at its body's pose from the last step, turned by its lever's angle.
fn transform(world: &World, p: &Prop, lever: Option<f64>) -> Transform {
    let pose = match p.body.and_then(|b| world.pose(b)) {
        Some(body) => body.compose(&p.pose),
        None => p.pose,
    };
    let mut rotation = pose.rotation.as_quat();
    if let (Motion::Lever(_), Some(angle)) = (p.motion, lever) {
        rotation *= Quat::from_rotation_x(f32_of(angle));
    }
    Transform::from_translation(pose.position.as_vec3()).with_rotation(rotation)
}

/// Moves every prop and needle to the solver's values, lights every lamp, and sets every material for the view.
pub(super) fn draw(
    mut commands: Commands,
    mut was_flow: Local<bool>,
    lab: Res<Lab>,
    mut props: Query<(Entity, &PropView, &mut Transform), Without<Needle>>,
    mut needles: Query<(&Needle, &mut Transform), Without<PropView>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Translucent bodies cast no shadows in the flow view, so the conductors beneath them read.
    let toggled = *was_flow != lab.flow_view;
    *was_flow = lab.flow_view;
    for (entity, view, mut t) in &mut props {
        if toggled {
            if lab.flow_view {
                commands.entity(entity).insert(NotShadowCaster);
            } else {
                commands.entity(entity).remove::<NotShadowCaster>();
            }
        }
        let Some(placed) = lab.benches.get(view.bench) else { continue };
        let Some(p) = placed.props.get(view.prop) else { continue };
        let lever = match p.motion {
            Motion::Lever(n) => placed.cues.levers.get(usize::from(n)).copied(),
            Motion::Still => None,
        };
        if p.body.is_some() || lever.is_some() {
            *t = transform(&lab.world, p, lever);
        }
        if let Some(mut m) = materials.get_mut(&view.material) {
            restyle(&mut m, p, &placed.cues, lab.flow_view);
        }
    }
    for (needle, mut t) in &mut needles {
        let Some(placed) = lab.benches.get(needle.bench) else { continue };
        let Some(g) = placed.gauges.get(needle.gauge) else { continue };
        let value = placed.cues.gauges.get(usize::from(g.index)).copied().unwrap_or(0.0);
        let n = g.facing.as_vec3().normalize_or(Vec3::Z);
        t.rotation = Quat::from_axis_angle(n, dial(value)) * face_rotation(g.facing);
    }
}

/// Sets a prop's material from its cues and the view.
fn restyle(m: &mut StandardMaterial, p: &Prop, cues: &super::kit::Cues, flow_view: bool) {
    let alpha = if flow_view { 0.18 } else { 1.0 };
    let mode = if flow_view { AlphaMode::Blend } else { AlphaMode::Opaque };
    if m.alpha_mode != mode {
        m.alpha_mode = mode;
    }
    match p.paint {
        Paint::Rgb(rgb, _) => set_colour(m, colour(rgb).with_alpha(alpha)),
        Paint::Glow(n, rgb) => {
            let glow = cues.glows.get(usize::from(n)).copied().unwrap_or(0.0);
            let lit = colour(rgb).to_linear() * f32_of(glow * 40.0);
            if m.emissive != lit {
                m.emissive = lit;
            }
            let base = if glow > 0.02 { colour(rgb) } else { Color::srgb(0.75, 0.75, 0.72) };
            set_colour(m, base.with_alpha(if flow_view { 0.6 } else { 0.85 }));
            if m.alpha_mode != AlphaMode::Blend {
                m.alpha_mode = AlphaMode::Blend;
            }
        }
        Paint::Fuse(n, rgb) => {
            let blown = cues.fuses.get(usize::from(n)).copied().unwrap_or(false);
            let c = if blown { colour(rgb).darker(0.35) } else { colour(rgb) };
            set_colour(m, c.with_alpha(alpha));
        }
        Paint::Heat(n, rgb) => {
            let t = cues.heats.get(usize::from(n)).copied().unwrap_or(293.15);
            let tint = if flow_view { heat_colour(t).to_linear() * 2.0 } else { LinearRgba::BLACK };
            if m.emissive != tint {
                m.emissive = tint;
            }
            set_colour(m, colour(rgb).with_alpha(if flow_view { 0.35 } else { 1.0 }));
        }
    }
}

fn set_colour(m: &mut StandardMaterial, c: Color) {
    if m.base_color != c {
        m.base_color = c;
    }
}

/// The heat overlay's colour for a temperature: blue at 20 °C through green and yellow to red at 100 °C.
pub(super) fn heat_colour(kelvin: f64) -> Color {
    let x = f32_of(((kelvin - 293.15) / 80.0).clamp(0.0, 1.0));
    Color::hsl(240.0 * (1.0 - x), 0.9, 0.5)
}
