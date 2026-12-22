//! Where things are drawn: the one place a position in metres becomes the renderer's single precision
//! (`docs/design/look-stability.md`, MS-1).
//!
//! A lab gives each thing it draws a [`Placed`], in its own coordinates and in `f64`, and never touches a `Transform`;
//! [`place`] writes every transform, the camera's too, once a frame. The world's place of the camera's [`Stage`] is taken
//! away in `f64` first, so a thing by the camera is as sharp 60 km from the world's origin as at it; narrowed first,
//! as every lab once did, it steps by 4 mm there and shakes as the camera moves.

use bevy::prelude::*;
use kn_body::Pose;
use kn_math::{DQuat, DVec3};

use crate::beat::{Before, Leap, Moment};
use crate::camera::Flyer;
use crate::slim::{self, Slim};

/// The anchor's grid, m, and how far from it along an axis the eye goes before it moves. A single-precision metre steps by
/// 0.015 mm at 256 m.
const GRID: f64 = 256.0;
const LEASH: f64 = 192.0;

/// Where the lab stands in the world, and the point near the camera the renderer measures from.
#[derive(Resource, Clone, Copy, Debug, Default)]
pub struct Stage {
    /// The lab's origin in the world, m.
    aside: DVec3,
    /// The renderer's origin in the world, m, on the [`GRID`].
    anchor: DVec3,
}

/// `p` to the nearest point of the [`GRID`].
fn snapped(p: DVec3) -> DVec3 {
    (p / GRID).round() * GRID
}

impl Stage {
    /// A stage whose lab stands `metres` from the world's origin (`--far`), to the nearest point of the [`GRID`]: the
    /// picture must not change with it by a single bit.
    #[must_use]
    pub fn far(metres: f64) -> Self {
        let aside = snapped(DVec3::new(0.8, 0.0, 0.6) * metres);
        Self { aside, anchor: aside }
    }

    /// The lab's origin in the world, m.
    #[must_use]
    pub const fn aside(&self) -> DVec3 {
        self.aside
    }

    /// The lab's point `p` as the renderer has it, for what is drawn afresh each frame (lines).
    #[must_use]
    pub fn point(&self, p: DVec3) -> Vec3 {
        (p + self.aside - self.anchor).as_vec3()
    }

    /// The renderer's point `p` in the lab's coordinates, for what the pointer is on.
    #[must_use]
    pub fn lab(&self, p: Vec3) -> DVec3 {
        p.as_dvec3() + self.anchor - self.aside
    }
}

/// Where a drawn thing is, in the lab's coordinates, m: its `Transform` is written from this and from nothing else.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
#[require(Transform, Before, Leap)]
pub struct Placed {
    /// Its origin.
    pub position: DVec3,
    /// Its orientation.
    pub rotation: DQuat,
    /// How it turns, where it may turn more than half a turn in a beat.
    pub whirl: Whirl,
    /// Its mesh's stretch along its own axes.
    pub scale: Vec3,
}

/// How fast a drawn thing turns and what of it goes straight meanwhile, so that between two beats it is drawn on the way
/// it went ([`Moment::whirled`]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Whirl {
    /// rad/s, about each of the lab's axes.
    pub rate: DVec3,
    /// The point it turns about, in its own axes, m: a blade's hub. Its own origin unless said.
    pub pivot: DVec3,
}

impl Whirl {
    /// Still.
    pub const NONE: Self = Self { rate: DVec3::ZERO, pivot: DVec3::ZERO };
}

impl Placed {
    /// At a body's pose.
    #[must_use]
    pub const fn of(pose: &Pose) -> Self {
        Self { position: pose.position, rotation: pose.rotation, whirl: Whirl::NONE, scale: Vec3::ONE }
    }

    /// At `position`, unturned.
    #[must_use]
    pub const fn at(position: DVec3) -> Self {
        Self { position, rotation: DQuat::IDENTITY, whirl: Whirl::NONE, scale: Vec3::ONE }
    }

    /// Turned by `rotation`.
    #[must_use]
    pub const fn turned(self, rotation: DQuat) -> Self {
        Self { rotation, ..self }
    }

    /// Turning at `rate`, rad/s, about each of the lab's axes.
    #[must_use]
    pub const fn whirling(self, rate: DVec3) -> Self {
        Self { whirl: Whirl { rate, pivot: DVec3::ZERO }, ..self }
    }

    /// Turning at `rate` about the lab's point `hub`, m.
    #[must_use]
    pub fn whirling_about(self, rate: DVec3, hub: DVec3) -> Self {
        Self { whirl: Whirl { rate, pivot: self.rotation.inverse() * (hub - self.position) }, ..self }
    }

    /// Stretched by `scale`.
    #[must_use]
    pub const fn scaled(self, scale: Vec3) -> Self {
        Self { scale, ..self }
    }
}

impl From<Transform> for Placed {
    /// A bench's own small part, laid out in single precision near the lab's origin.
    fn from(t: Transform) -> Self {
        Self { scale: t.scale, ..Self::at(t.translation.as_dvec3()).turned(t.rotation.as_dquat().normalize()) }
    }
}

/// Moves the anchor with the camera, a grid step at a time, before anything is drawn in the frame.
pub(crate) fn settle(mut stage: ResMut<Stage>, moment: Res<Moment>, camera: Query<&Flyer>) {
    let Ok(flyer) = camera.single() else { return };
    let eye = flyer.view(*moment).0 + stage.aside;
    if (eye - stage.anchor).abs().max_element() > LEASH {
        stage.anchor = snapped(eye);
    }
}

/// What says where a thing is drawn, and its transform.
type Drawn = (Ref<'static, Placed>, Ref<'static, Before>, &'static Leap, Option<&'static Slim>, &'static mut Transform);

/// Where the camera is and what its picture covers, and its transform.
type Seeing = (&'static Flyer, Option<&'static Camera>, Option<&'static Projection>, &'static mut Transform);

/// Writes every placed thing's transform and the camera's as they are at the picture's moment, after the lab has moved
/// them.
pub(crate) fn place(
    (stage, moment): (Res<Stage>, Res<Moment>),
    mut placed: Query<Drawn>,
    mut camera: Query<Seeing, Without<Placed>>,
) {
    let all = stage.is_changed();
    let seen = camera.iter().next().map(|(flyer, camera, lens, _)| (flyer.view(*moment).0, slim::pixel(camera, lens)));
    for (now, before, leap, slim, mut t) in &mut placed {
        if let (Some(slim), Some((eye, pixel))) = (slim, seen) {
            let p = moment.of(before.0, *now, *leap);
            let scale = slim.wide(&p, eye, pixel);
            t.set_if_neq(Transform { translation: stage.point(p.position), rotation: p.rotation.as_quat(), scale });
            continue;
        }
        // One that stands still is written once more after it stopped.
        if all || now.is_changed() || before.is_changed() || before.0.is_some_and(|b| b != *now) {
            let p = moment.of(before.0, *now, *leap);
            *t = Transform { translation: stage.point(p.position), rotation: p.rotation.as_quat(), scale: p.scale };
        }
    }
    for (flyer, .., mut t) in &mut camera {
        let (eye, rotation) = flyer.view(*moment);
        *t = Transform::from_translation(stage.point(eye)).with_rotation(rotation);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A point 3 m before an eye that slides by a tenth of a millimetre a step: narrowed after the anchor is taken
    /// away, it stays within a single-precision step at 256 m of where it is from the eye, however far out.
    #[test]
    fn a_thing_by_the_eye_is_as_sharp_far_out_as_at_the_origin() {
        for metres in [0.0, 60_000.0, 400_000.0] {
            let stage = Stage::far(metres);
            for k in 0..100 {
                let eye = DVec3::new(120.3 + 1e-4 * f64::from(k), 1.7, -80.1);
                let thing = eye + DVec3::new(0.4, -0.2, -3.0);
                let seen = (stage.point(thing) - stage.point(eye)).as_dvec3();
                assert!((seen - (thing - eye)).length() < 3e-5, "{metres} m out, step {k}: {seen}");
            }
        }
    }
}
