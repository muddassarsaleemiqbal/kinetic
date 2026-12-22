//! Through the first person's eyes (`V`): `kn-camera`'s first-person camera fed from the first full body on the bench,
//! writing the Bevy camera's transform and field of view. The camera only reads the bodies (§6.4).

use bevy::prelude::*;
use kn_camera::vor::Tilt;
use kn_camera::{Fall, Frame, Settings, View};
use kn_couple_person::Person;
use kn_math::{DVec3, det};
use kn_person::Look;
use kn_person::balance::fall::State;
use kn_person::body::Segment;
use kn_physics::World;
use kn_shell::camera::Flyer;

use crate::sim::{Lab, LabRes};

/// The eye ahead of the head and neck's centre and above it, m (estimate).
const EYE: DVec3 = DVec3::new(0.08, 0.06, 0.0);
/// The eye over the standing centre of mass, of the stature (the eye at 0.94 of it, the centre of mass at 0.55:
/// de Leva's and ISO 7250's proportions, rounded).
const EYE_OVER_CENTRE: f64 = 0.94 - 0.55;

/// The camera's frame from `person` in `world`.
pub(crate) fn frame_of(person: &Person, world: &World) -> Option<Frame> {
    let head = world.pose(person.body(Segment::HeadNeck)?)?;
    let pelvis = world.pose(person.body(Segment::Pelvis)?)?;
    let forward = pelvis.rotation * DVec3::X;
    let yaw = det::atan2(forward.z, forward.x);
    let (c, _) = person.centre_of_mass(world);
    let stature = person.layout().build.stature().value();
    let plan_eye = c + DVec3::Y * (EYE_OVER_CENTRE * stature);
    let head_forward = head.rotation * DVec3::X;
    let head_right = head.rotation * DVec3::Z;
    let head_tilt = Tilt {
        roll: det::asin(det::clamp(-head_right.y, -1.0, 1.0)),
        pitch: det::asin(det::clamp(head_forward.y, -1.0, 1.0)),
    };
    let fall = match person.fall_state() {
        State::Standing | State::Airborne | State::Landing => Fall::Upright,
        State::GettingUp(_) => Fall::GettingUp,
        _ => Fall::Falling,
    };
    Some(Frame {
        plan_eye,
        head_eye: head.position + head.rotation * EYE,
        head_tilt,
        reference: Tilt::default(),
        look: Look { yaw, pitch: 0.0 },
        fall,
        ..Frame::default()
    })
}

/// The view this beat, if the lab looks through someone's eyes.
pub(crate) fn view(lab: &mut Lab, dt: f64) -> Option<View> {
    if !lab.first_person {
        return None;
    }
    let frame = frame_of(lab.site.first_person()?, lab.site.world())?;
    Some(lab.camera.update(&frame, &Settings::default(), dt))
}

/// Whether the first person's view was asked for and is not shown, or is shown and no longer asked for.
pub(crate) fn turned(lab: Res<LabRes>, camera: Query<&Flyer>) -> bool {
    camera.iter().any(|f| f.through.is_some() != lab.0.first_person)
}

/// Writes the first person's view to the camera, over the flying camera's.
pub(crate) fn first_person(time: Res<Time>, mut lab: ResMut<LabRes>, mut camera: Query<(&mut Flyer, &mut Projection)>) {
    let v = view(&mut lab.0, time.delta_secs_f64());
    let Ok((mut flyer, mut projection)) = camera.single_mut() else { return };
    flyer.through = v.as_ref().map(|v| (v.eye, v.rotation()));
    let Some(v) = v else { return };
    if let Projection::Perspective(p) = projection.as_mut() {
        // Bevy's field of view is vertical; the view's is horizontal, at the window's aspect.
        let aspect = f64::from(p.aspect_ratio.max(0.1));
        let half = det::tan(v.fov.to_radians() * 0.5);
        p.fov = kn_shell::draw::f32_of(2.0 * det::atan(half / aspect));
        p.near = kn_shell::draw::f32_of(v.near);
    }
}

#[cfg(test)]
mod tests {
    use crate::sim::{Act, Lab};

    /// Through the eyes of bench 1's standing worker: the eye about 1.65 m up over their feet, looking along +x.
    #[test]
    fn the_eye_is_the_first_persons() {
        let mut lab = Lab::new();
        lab.act(Act::View);
        lab.frame();
        let v = super::view(&mut lab, 1.0 / 60.0).expect("a view");
        eprintln!("{v:?}");
        assert!((1.5..1.8).contains(&v.eye.y) && v.yaw.abs() < 0.05 && v.fov > 60.0, "{v:?}");
    }
}
