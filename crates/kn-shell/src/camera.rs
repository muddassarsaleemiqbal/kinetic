//! The free-flying camera: WASD to fly where it looks, the right mouse button held to look around, Q and E down and
//! up, Shift to go four times faster and Alt four times slower.

use bevy::input::mouse::AccumulatedMouseMotion;
use bevy::prelude::*;
use kn_math::{DQuat, DVec3};

use crate::beat::Moment;
use crate::daylight;

/// Flying speed, in metres a second.
const SPEED: f32 = 6.0;
/// How near to what it was set to look at the camera has to be put for it to fly slower, m, and the least share of its speed it keeps: past nuts and bolts at six
/// metres a second a hand's breadth goes by in a picture.
const CLOSE: f64 = 5.0;
const CREEPS: f64 = 0.1;
/// Turn per mouse count, in radians.
const LOOK: f32 = 0.003;

/// The flying camera: where its eye is, in the lab's coordinates, and where it looks. Its `Transform` is written from
/// this ([`crate::stage`]).
#[derive(Component, Default)]
pub struct Flyer {
    /// Its eye, m.
    pub eye: DVec3,
    /// A view it shows instead of its own from the last beat on: someone's eye and how their head is turned.
    pub through: Option<(DVec3, DQuat)>,
    /// The view of a beat ago.
    seen: Option<(DVec3, DQuat)>,
    /// How far it was carried in the last beat, m.
    ride: DVec3,
    /// What it was set to look at from close by.
    small: Option<DVec3>,
    yaw: f32,
    pitch: f32,
}

/// Spawns the flying camera a little above the ground, looking slightly down.
pub fn spawn(mut commands: Commands) {
    commands.spawn((
        Camera3d::default(),
        daylight::lens(),
        Flyer { eye: DVec3::new(0.0, 3.0, 12.0), pitch: -0.25, ..Flyer::default() },
    ));
}

/// Moves and turns the camera from the keys and mouse.
pub fn fly(
    time: Res<Time<Real>>,
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    mut camera: Query<&mut Flyer>,
) {
    let Ok(mut flyer) = camera.single_mut() else { return };
    if buttons.pressed(MouseButton::Right) {
        flyer.yaw -= motion.delta.x * LOOK;
        flyer.pitch = (flyer.pitch - motion.delta.y * LOOK).clamp(-1.5, 1.5);
    }
    let turned = flyer.rotation();
    let mut way = Vec3::ZERO;
    for (key, dir) in [
        (KeyCode::KeyW, turned * Vec3::NEG_Z),
        (KeyCode::KeyS, turned * Vec3::Z),
        (KeyCode::KeyA, turned * Vec3::NEG_X),
        (KeyCode::KeyD, turned * Vec3::X),
        (KeyCode::KeyE, Vec3::Y),
        (KeyCode::KeyQ, Vec3::NEG_Y),
    ] {
        if keys.pressed(key) {
            way += dir;
        }
    }
    let fast = if keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]) { 4.0 } else { 1.0 };
    let slow = if keys.any_pressed([KeyCode::AltLeft, KeyCode::AltRight]) { 0.25 } else { 1.0 };
    let step = (way.normalize_or_zero() * SPEED * fast * slow * time.delta_secs()).as_dvec3() * flyer.pace();
    flyer.eye += step;
}

/// The one of `at` with the most of the others within `far` of it, m, the first of equals: where to look at a scene too wide to be seen whole.
#[must_use]
pub fn crowd(at: &[DVec3], far: f64) -> Option<DVec3> {
    let near = |p: DVec3| at.iter().filter(|q| q.distance_squared(p) < far * far).count();
    at.iter().rev().copied().max_by_key(|&p| near(p))
}

impl Flyer {
    /// Puts the camera at `eye`, looking at `target`, both in the lab's coordinates.
    pub fn aim(&mut self, eye: DVec3, target: DVec3) {
        let d = (target - eye).as_vec3().normalize_or(Vec3::NEG_Z);
        self.yaw = (-d.x).atan2(-d.z);
        self.pitch = d.y.clamp(-1.0, 1.0).asin();
        self.eye = eye;
        self.ride = DVec3::ZERO;
        self.small = Some(target).filter(|t| t.distance(eye) < CLOSE);
    }

    /// The share of its speed it flies at: less by something small it was set before, more again as it leaves that.
    fn pace(&self) -> f64 {
        self.small.map_or(1.0, |at| (at.distance(self.eye) / CLOSE).clamp(CREEPS, 1.0))
    }

    /// Carries the camera by `way`, as far as what it follows went in this beat.
    pub fn carry(&mut self, way: DVec3) {
        self.eye += way;
        self.ride += way;
        self.small = self.small.map(|at| at + way);
    }

    /// Puts the camera `way` further at once: what it goes along with was put elsewhere, and no picture is taken between.
    pub fn jump(&mut self, way: DVec3) {
        self.carry(way);
        self.ride = DVec3::ZERO;
    }

    /// A beat begins: the last one's view is the one before.
    pub(crate) const fn turn_over(&mut self) {
        self.ride = DVec3::ZERO;
        self.seen = self.through;
    }

    /// How it is turned.
    #[must_use]
    pub fn rotation(&self) -> Quat {
        Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, 0.0)
    }

    /// The way it looks.
    #[must_use]
    pub fn forward(&self) -> Vec3 {
        self.rotation() * Vec3::NEG_Z
    }

    /// The eye and the turn the picture of `moment` is drawn from.
    pub(crate) fn view(&self, moment: Moment) -> (DVec3, Quat) {
        let Some((eye, turned)) = self.through else {
            return (moment.between(self.eye - self.ride, self.eye), self.rotation());
        };
        let (before, first) = self.seen.unwrap_or((eye, turned));
        (moment.between(before, eye), moment.turned(first, turned).as_quat())
    }
}

/// The point on the ground about eight metres ahead of the camera, where a demo appears.
#[must_use]
pub fn spot_ahead(flyer: &Flyer) -> DVec3 {
    let f = flyer.forward();
    let ahead = Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::NEG_Z);
    let p = flyer.eye + ahead.as_dvec3() * 8.0;
    DVec3::new((p.x * 2.0).round() / 2.0, 0.0, (p.z * 2.0).round() / 2.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Of a row 10 m apart and three that stand within a metre of one another far off, it is the three that are looked at.
    #[test]
    fn a_wide_scene_is_seen_where_most_stand() {
        let row = (0..9).map(|k| DVec3::X * 10.0 * f64::from(k));
        let all: Vec<_> = row.chain([DVec3::Z * 500.0, DVec3::Z * 500.5, DVec3::Z * 501.0]).collect();
        assert_eq!(crowd(&all, 5.0), Some(DVec3::Z * 500.0));
        assert_eq!(crowd(&[], 5.0), None);
    }

    /// Set 0.8 m before a bolt it creeps, 12 m before a machine it flies as ever, and it is as fast again once it has left the bolt.
    #[test]
    fn it_flies_slowly_past_what_is_small() {
        let mut flyer = Flyer::default();
        flyer.aim(DVec3::Z * 0.8, DVec3::ZERO);
        assert!((flyer.pace() - 0.16).abs() < 1e-9);
        flyer.carry(DVec3::X * 40.0);
        assert!((flyer.pace() - 0.16).abs() < 1e-9);
        flyer.eye += DVec3::Z * 9.0;
        assert!((flyer.pace() - 1.0).abs() < 1e-9);
        flyer.aim(DVec3::Z * 12.0, DVec3::ZERO);
        assert!((flyer.pace() - 1.0).abs() < 1e-9);
    }
}
