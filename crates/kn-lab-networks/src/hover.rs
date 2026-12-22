//! Point and read: the part, cable, hose or gauge under the pointer, and its values from the solver beside it.

use bevy::prelude::*;
use bevy::text::FontSize;
use bevy::window::{CursorLeft, CursorMoved, PrimaryWindow};
use kn_math::{DQuat, DVec3};
use kn_physics::Shape;

use super::bench::Lab;
use kn_shell::Stage;
use kn_shell::camera::Flyer;

/// The reading beside the pointer.
#[derive(Component)]
pub(super) struct Tip;

pub(super) fn spawn(mut commands: Commands) {
    commands.spawn((
        Tip,
        Text::new(""),
        TextFont { font_size: FontSize::Px(13.0), ..default() },
        TextColor(Color::srgb(1.0, 1.0, 0.92)),
        BackgroundColor(Color::srgba(0.05, 0.05, 0.1, 0.85)),
        Node { position_type: PositionType::Absolute, padding: UiRect::all(px(5.0)), ..default() },
        Visibility::Hidden,
    ));
}

/// Where the pointer is over the window, followed from the window system's own pointer messages, which a person's mouse
/// and the agent player's both make.
#[derive(bevy::ecs::system::SystemParam)]
pub(super) struct Pointer<'w, 's> {
    moved: MessageReader<'w, 's, CursorMoved>,
    left: MessageReader<'w, 's, CursorLeft>,
    last: Local<'s, Option<Vec2>>,
}

impl Pointer<'_, '_> {
    fn now(&mut self) -> Option<Vec2> {
        if let Some(m) = self.moved.read().last() {
            *self.last = Some(m.position);
        }
        if self.left.read().last().is_some() {
            *self.last = None;
        }
        *self.last
    }
}

/// Finds what is under the pointer and shows its reading.
pub(super) fn read(
    lab: Res<Lab>,
    stage: Res<Stage>,
    mut pointer: Pointer,
    window: Query<&Window, With<PrimaryWindow>>,
    camera: Query<(&Camera, &GlobalTransform), With<Flyer>>,
    mut tip: Query<(&mut Text, &mut Node, &mut Visibility), With<Tip>>,
) {
    let pointer = pointer.now();
    let Ok((mut text, mut node, mut vis)) = tip.single_mut() else { return };
    let hit = window.single().ok().and_then(|w| pointer.map(|c| (c, w.width()))).and_then(|(cursor, width)| {
        let (cam, at) = camera.single().ok()?;
        let ray = cam.viewport_to_world(at, cursor).ok()?;
        pick(&lab, stage.lab(ray.origin), ray.direction.as_vec3().as_dvec3()).map(|(b, p)| (b, p, cursor, width))
    });
    let Some((bench, probe, cursor, width)) = hit else {
        if *vis != Visibility::Hidden {
            *vis = Visibility::Hidden;
        }
        return;
    };
    let Some(b) = lab.benches.get(bench) else { return };
    let reading = super::legend::ascii(&b.bench.read(&lab.world, probe));
    if reading.is_empty() {
        *vis = Visibility::Hidden;
        return;
    }
    if text.0 != reading {
        text.0 = reading;
    }
    // Beside the pointer, on whichever side has room.
    let left = if cursor.x > width - 340.0 { cursor.x - 330.0 } else { cursor.x + 18.0 };
    node.left = px(left);
    node.top = px(cursor.y + 18.0);
    *vis = Visibility::Inherited;
}

/// The nearest probe the ray meets: (bench, probe).
fn pick(lab: &Lab, origin: DVec3, dir: DVec3) -> Option<(usize, u16)> {
    let mut best: Option<(f64, usize, u16)> = None;
    let mut offer = |t: Option<f64>, bench: usize, probe: u16| {
        if let Some(t) = t
            && t > 0.0
            && best.is_none_or(|(bt, _, _)| t < bt)
        {
            best = Some((t, bench, probe));
        }
    };
    for (n, b) in lab.benches.iter().enumerate() {
        for p in &b.props {
            let Some(probe) = p.probe else { continue };
            let pose = match p.body.and_then(|body| lab.world.pose(body)) {
                Some(body) => body.compose(&p.pose),
                None => p.pose,
            };
            offer(hit_shape(origin, dir, p.shape, pose.position, pose.rotation), n, probe);
        }
        for g in &b.gauges {
            offer(hit_sphere(origin, dir, g.at, g.radius), n, g.probe);
        }
        for w in &b.wires {
            let mut path = w.path.clone();
            for &(i, body, local) in &w.riders {
                if let (Some(p), Some(pose)) = (path.get_mut(i), lab.world.pose(body)) {
                    *p = pose.transform_point(local);
                }
            }
            let line = kn_flowview::tube::curve(&path);
            for pair in line.windows(2) {
                if let [a, c] = pair {
                    offer(hit_segment(origin, dir, *a, *c, w.radius + 0.008), n, w.probe);
                }
            }
        }
    }
    best.map(|(_, b, p)| (b, p))
}

/// Where a ray meets a shape, by its bounding box (a cylinder's or capsule's along local x).
fn hit_shape(origin: DVec3, dir: DVec3, shape: Shape, at: DVec3, rotation: DQuat) -> Option<f64> {
    let half = match shape {
        Shape::Box { half_extents } => half_extents,
        Shape::Sphere { radius } => return hit_sphere(origin, dir, at, radius.value()),
        Shape::Capsule { half_length, radius } => {
            let r = radius.value();
            DVec3::new(half_length.value() + r, r, r)
        }
        Shape::Cylinder { half_length, radius } => DVec3::new(half_length.value(), radius.value(), radius.value()),
    };
    let inv = rotation.inverse();
    let (o, d) = (inv * (origin - at), inv * dir);
    let half = half.max(DVec3::splat(0.015));
    let (mut near, mut far) = (f64::NEG_INFINITY, f64::INFINITY);
    for (o, d, h) in [(o.x, d.x, half.x), (o.y, d.y, half.y), (o.z, d.z, half.z)] {
        if d.abs() < 1e-12 {
            if o.abs() > h {
                return None;
            }
            continue;
        }
        let (a, b) = ((-h - o) / d, (h - o) / d);
        near = near.max(a.min(b));
        far = far.min(a.max(b));
    }
    (near <= far && far > 0.0).then_some(near)
}

/// Where a ray meets a sphere.
fn hit_sphere(origin: DVec3, dir: DVec3, centre: DVec3, r: f64) -> Option<f64> {
    let oc = origin - centre;
    let b = oc.dot(dir);
    let c = oc.length_squared() - r * r;
    let disc = b * b - c;
    (disc >= 0.0).then(|| -b - libm::sqrt(disc))
}

/// Where a ray passes within `r` of a segment: the distance along the ray at its closest approach.
fn hit_segment(origin: DVec3, dir: DVec3, a: DVec3, b: DVec3, r: f64) -> Option<f64> {
    let u = b - a;
    let w = origin - a;
    let (uu, ud, uw, dw) = (u.dot(u), u.dot(dir), u.dot(w), dir.dot(w));
    let denom = uu - ud * ud;
    if uu < 1e-12 || denom.abs() < 1e-12 {
        return None;
    }
    let s = ((uw - ud * dw) / denom).clamp(0.0, 1.0);
    let t = (s * ud - dw).max(0.0);
    let gap = (origin + dir * t - (a + u * s)).length();
    (gap <= r).then_some(t)
}
