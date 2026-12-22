use kn_impact::{Glazing, Kind, Pane, Rebate};
use kn_math::DVec3;
use kn_physics::{BodyDesc, Drive, JointDesc, JointId, JointKind, JointMotion, Material, Pose, Settings, Shape, World};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use super::Racked;

/// The window, m: 0.9 wide and 0.6 high.
const SIZE: [f64; 2] = [0.9, 0.6];
/// How fast its frame is pushed over, rad/s.
const RATE: f64 = 0.02;

/// A cab's side frame of two posts hinged on a sill under a header, one post turned over slowly: its driven hinge, and
/// the window in it.
fn frame() -> (World, JointId, Racked) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let [b, h] = SIZE;
    let corners = [DVec3::ZERO, DVec3::X * b, DVec3::new(b, h, 0.0), DVec3::Y * h];
    let [p0, p1, p2, p3] = corners;
    let bar = 0.05;
    let mut part = |size: DVec3, at: DVec3, fixed: bool| {
        let (shape, pose) = (Shape::cuboid(size), Pose::at(at));
        let desc = if fixed { BodyDesc::fixed } else { BodyDesc::dynamic };
        let id = world.add_body(&desc(shape, Material::STEEL, pose)).unwrap();
        world.set_group(id, 1);
        id
    };
    let sill = part(DVec3::new(b, bar, bar), 0.5 * (p0 + p1), true);
    let left = part(DVec3::new(bar, h, bar), 0.5 * (p0 + p3), false);
    let right = part(DVec3::new(bar, h, bar), 0.5 * (p1 + p2), false);
    let header = part(DVec3::new(b, bar, bar), 0.5 * (p3 + p2), false);
    let centre = [sill, left, right, header].map(|id| (id, world.pose(id).unwrap().position));
    let [sill, left, right, header] = centre;
    let mut pin = |(a, ca): (_, DVec3), (b, cb): (_, DVec3), at: DVec3| {
        let hinge = JointKind::Hinge { limits: None };
        world.add_joint(a, b, &JointDesc::new(hinge, at - ca, at - cb, DVec3::Z)).unwrap()
    };
    let foot = pin(sill, left, p0);
    pin(sill, right, p1);
    pin(left, header, p3);
    pin(right, header, p2);
    let damping = 1e5;
    let drive =
        Drive::Torque { torque: NewtonMeters::new(damping * RATE), damping: NewtonMeterSecondsPerRadian::new(damping) };
    world.set_joint_drive(foot, drive);
    let rebate =
        Rebate { size: SIZE.map(Meters::new), thickness: Meters::new(0.004), gaps: [0.005, 0.004].map(Meters::new) };
    let window = Racked::on(&world, [(sill.0, p0), (sill.0, p1), (header.0, p2), (left.0, p3)], rebate).unwrap();
    (world, foot, window)
}

/// Leaning over, a side frame turns its pane in its rebate for `2 (5/600 + 4/900)` = 25.6 mrad, 15.3 mm at its head, and
/// then racks it: a laminated pane's plies crack 1.92 mrad on, 55 MPa over the glass's 28.7 GPa, and a toughened one,
/// bearing 135, dices at 4.71.
#[test]
fn a_leaning_frame_breaks_its_panes_once_they_have_turned_in_it() {
    let (mut world, foot, window) = frame();
    let mut panes = [Kind::Laminated { crack: 5.0, tear: 250.0 }, Kind::Toughened { dice: 15.0 }].map(Glazing::new);
    let mut broke = [None; 2];
    let step = world.settings().step.value();
    while broke[1].is_none() {
        world.step();
        let Some(JointMotion::Turning { angle, .. }) = world.joint_motion(foot) else { panic!("no hinge") };
        assert!(angle.value().abs() < 0.04, "{panes:?}");
        for (pane, at) in panes.iter_mut().zip(&mut broke) {
            window.rack(&world, pane);
            if pane.pane != Pane::Intact && at.is_none() {
                *at = Some(angle.value().abs());
            }
        }
    }
    let clear = 2.0 * (0.005 / 0.6 + 0.004 / 0.9);
    let glass = 70e9 / 2.44;
    for (at, strength) in broke.into_iter().zip([55e6, 135e6]) {
        let hand = clear + strength / glass;
        assert!((at.unwrap() - hand).abs() < 1.5 * RATE * step, "{at:?} against {hand}");
    }
    assert!(matches!(panes[0].pane, Pane::Cracked { .. }) && panes[1].pane == Pane::Diced, "{panes:?}");
}
