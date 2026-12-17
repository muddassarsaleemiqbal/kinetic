//! Sleep with drives at rest (`tyres-tracks-rail.md` §4.2, step 6; `consistency.md`, "Sleep with drives at rest"): a
//! drive set again unchanged is no change, so a tree that a steady drive holds still falls asleep, and a changed drive
//! wakes it.

use kn_math::DVec3;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

use super::joint_here;
use crate::{BodyDesc, Drive, JointKind, Material, Pose, Settings, Shape, World};

/// A 0.6 m steel bar (11.8 kg) hinged to a fixed post at its end, about z, between stops at ±0.1 rad, its drive
/// 100 N·m (three times gravity's 34.7 N·m about the hinge) set again every step, as a controller sets it. Pressed
/// against a stop it is still, so it falls asleep within 2 s; the same drive set for another second keeps it asleep,
/// its pose unchanged to the bit. The drive turned to −100 N·m wakes it in the same call, and in a second it swings to
/// the other stop: its tip moves the chord of 0.2 rad at 0.6 m, `2 · 0.6 · sin 0.1` = 0.1198 m, within 1 mm. A drive
/// kept every driven tree awake, so the bar never slept (`decisions.md` §25).
#[test]
fn a_bar_driven_against_its_stop_falls_asleep_and_a_new_drive_wakes_it() {
    let mut w = World::new(Settings::default());
    let hinge_at = DVec3::Y;
    let post = Shape::cuboid(DVec3::splat(0.05));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(hinge_at - DVec3::X * 0.05))).unwrap();
    let bar = Shape::cuboid(DVec3::new(0.6, 0.05, 0.05));
    let bar = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(hinge_at + DVec3::X * 0.3))).unwrap();
    let stops = JointKind::Hinge { limits: Some([Radians::new(-0.1), Radians::new(0.1)]) };
    let hinge = w.add_joint(post, bar, &joint_here(&w, stops, post, bar, hinge_at, DVec3::Z)).unwrap();
    let drive = |torque: f64| Drive::Torque {
        torque: NewtonMeters::new(torque),
        damping: NewtonMeterSecondsPerRadian::new(0.0),
    };
    let tip = |w: &World| w.pose(bar).unwrap().transform_point(DVec3::X * 0.3);
    let mut slept = None;
    for n in 0..480 {
        w.set_joint_drive(hinge, drive(100.0));
        w.step();
        if slept.is_none() && w.is_asleep(bar) {
            slept = Some(n);
        }
    }
    assert!(slept.is_some(), "pressed against its stop, the bar never fell asleep in 2 s");
    let at = w.pose(bar).unwrap();
    for n in 0..240 {
        w.set_joint_drive(hinge, drive(100.0));
        w.step();
        assert!(w.is_asleep(bar), "the same drive woke the bar at step {n}");
    }
    let now = w.pose(bar).unwrap();
    assert!(now.position == at.position && now.rotation == at.rotation, "asleep, the bar moved");
    let pressed = tip(&w);
    w.set_joint_drive(hinge, drive(-100.0));
    assert!(!w.is_asleep(bar), "a new drive did not wake the bar");
    for _ in 0..240 {
        w.set_joint_drive(hinge, drive(-100.0));
        w.step();
    }
    let swung = (tip(&w) - pressed).length();
    let chord = 2.0 * 0.6 * 0.1_f64.sin();
    assert!((swung - chord).abs() < 1e-3, "its tip moved {swung} m, the stops' chord is {chord} m");
}
