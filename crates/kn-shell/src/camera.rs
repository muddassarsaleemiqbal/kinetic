//! The free-flying camera: WASD to fly where it looks, the right mouse button held to look around, Q and E down and
//! up, Shift to go four times faster.

use bevy::input::mouse::AccumulatedMouseMotion;
use bevy::prelude::*;

/// Flying speed, in metres a second.
const SPEED: f32 = 6.0;
/// Turn per mouse count, in radians.
const LOOK: f32 = 0.003;

/// The flying camera and where it looks.
#[derive(Component, Default)]
pub struct Flyer {
    yaw: f32,
    pitch: f32,
}

/// Spawns the flying camera a little above the ground, looking slightly down.
pub fn spawn(mut commands: Commands) {
    let (yaw, pitch) = (0.0, -0.25);
    commands.spawn((
        Camera3d::default(),
        Flyer { yaw, pitch },
        Transform::from_xyz(0.0, 3.0, 12.0).with_rotation(Quat::from_euler(EulerRot::YXZ, yaw, pitch, 0.0)),
    ));
}

/// Moves and turns the camera from the keys and mouse.
pub fn fly(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    mut camera: Query<(&mut Flyer, &mut Transform)>,
) {
    let Ok((mut flyer, mut t)) = camera.single_mut() else { return };
    if buttons.pressed(MouseButton::Right) {
        flyer.yaw -= motion.delta.x * LOOK;
        flyer.pitch = (flyer.pitch - motion.delta.y * LOOK).clamp(-1.5, 1.5);
        t.rotation = Quat::from_euler(EulerRot::YXZ, flyer.yaw, flyer.pitch, 0.0);
    }
    let mut way = Vec3::ZERO;
    for (key, dir) in [
        (KeyCode::KeyW, *t.forward()),
        (KeyCode::KeyS, *t.back()),
        (KeyCode::KeyA, *t.left()),
        (KeyCode::KeyD, *t.right()),
        (KeyCode::KeyE, Vec3::Y),
        (KeyCode::KeyQ, Vec3::NEG_Y),
    ] {
        if keys.pressed(key) {
            way += dir;
        }
    }
    let fast = if keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]) { 4.0 } else { 1.0 };
    t.translation += way.normalize_or_zero() * SPEED * fast * time.delta_secs();
}

impl Flyer {
    /// Puts the camera at `eye`, looking at `target`.
    pub fn aim(&mut self, t: &mut Transform, eye: Vec3, target: Vec3) {
        let d = (target - eye).normalize_or(Vec3::NEG_Z);
        self.yaw = (-d.x).atan2(-d.z);
        self.pitch = d.y.clamp(-1.0, 1.0).asin();
        *t = Transform::from_translation(eye).with_rotation(Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, 0.0));
    }
}

/// The point on the ground about eight metres ahead of the camera, where a demo appears.
#[must_use]
pub fn spot_ahead(t: &Transform) -> Vec3 {
    let ahead = Vec3::new(t.forward().x, 0.0, t.forward().z).normalize_or(Vec3::NEG_Z);
    let p = t.translation + ahead * 8.0;
    Vec3::new((p.x * 2.0).round() / 2.0, 0.0, (p.z * 2.0).round() / 2.0)
}
