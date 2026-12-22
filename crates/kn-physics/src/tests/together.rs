//! A machine's function locked whole (`world/lock/together.rs`; `lod-mechanical.md` §4.1): a boom on its lift cylinder,
//! whose pivot, pins and rod close a loop, and a drum with its geared motor.

use kn_math::DVec3;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons};

use super::{boom_on_a_cylinder, joint_here};
use crate::{BodyDesc, CouplingDesc, Drive, Effort, JointId, JointKind, JointMotion, LockError, Material, Pose};
use crate::{Settings, Shape, World};

/// The rod's push at rest with a stiff fall with its rate: a closed cylinder's line.
fn oil(force: f64) -> Drive {
    Drive::Force { force: Newtons::new(force), damping: NewtonSecondsPerMeter::new(1e6) }
}

/// Each of `joints` held by `torque` or `force`.
fn holds(w: &World, joints: &[JointId], torque: f64, force: f64) -> Vec<(JointId, Effort)> {
    let hold = |j: JointId| match w.joint_motion(j).unwrap() {
        JointMotion::Turning { .. } => Effort::Torque(NewtonMeters::new(torque)),
        JointMotion::Sliding { .. } => Effort::Force(Newtons::new(force)),
    };
    joints.iter().map(|&j| (j, hold(j))).collect()
}

/// The boom on its cylinder, its push the one that holds the load still: found by letting the load settle on a
/// line that falls with the rod's rate.
fn held_boom() -> (World, JointId, crate::BodyId, f64) {
    let (mut w, rod, load) = boom_on_a_cylinder(None);
    let rate = |w: &World| match w.joint_motion(rod).unwrap() {
        JointMotion::Sliding { rate, .. } => rate.value(),
        JointMotion::Turning { .. } => unreachable!(),
    };
    // The push that leaves the rod standing: the line's own fall read back into it.
    let mut push = 0.0;
    for _ in 0..240 {
        w.set_joint_drive(rod, oil(push));
        w.step();
        push -= 1e6 * rate(&w);
    }
    (w, rod, load, push)
}

/// A boom held on its cylinder locks with it as one part of the ground, stands exactly where it did, and takes its
/// oil's new pressure as what holds it while that is within its hold. Its hold is the change of the rod's push it can
/// take: within it the function stays, past it it is let go, whichever of its joints carries the load, and the oil
/// lifts the boom. One joint of it alone, or without another, is refused.
#[test]
fn a_boom_locks_with_the_cylinder_that_holds_it() {
    let (mut w, rod, load, push) = held_boom();
    let joints = w.moves_with(rod);
    assert_eq!(joints.len(), 3, "the boom's foot, the barrel's pin and the rod");
    let one = Effort::Force(Newtons::new(2e3));
    assert_eq!(w.lock_joint(rod, one), Err(LockError::Shared));
    assert_eq!(w.lock_joints(&holds(&w, &joints[..2], 0.0, 2e3)), Err(LockError::Shared));
    let stood = w.pose(load).unwrap();
    w.lock_joints(&holds(&w, &joints, 0.0, 2e3)).unwrap();
    assert!(joints.iter().all(|&j| w.is_locked(j)));
    for k in 0..240 {
        // The oil's push comes and goes by 1.5 kN of its hold's 2; the seals' 300 N of friction are part of the push it
        // stood on.
        let sway = 1.5e3 * f64::from(k % 3 - 1);
        w.set_joint_drive(rod, oil(push + sway));
        w.step();
    }
    assert!(w.is_locked(rod));
    assert_eq!(w.moving_parts().0, 0, "it stands as part of the ground");
    let at = w.pose(load).unwrap();
    assert!(
        (at.position - stood.position).length() < 1e-12,
        "it moved {:e} m",
        (at.position - stood.position).length()
    );
    // Past its hold, the step after.
    w.set_joint_drive(rod, oil(push + 2.0e3));
    w.step();
    assert!(!w.is_locked(rod) && joints.iter().all(|&j| !w.is_locked(j)));
    w.set_joint_drive(rod, oil(push + 2e4));
    for _ in 0..24 {
        w.step();
    }
    assert!(w.pose(load).unwrap().position.y > stood.position.y + 1e-3, "it does not lift");
    assert!(w.worst_loop_gap().unwrap().1.value() < 1e-6);
}

/// Unlocked with the push it was locked on, the boom hangs on it as before: within 0.1 mm of one that was never locked
/// after a second.
#[test]
fn an_unlocked_boom_hangs_on_its_oil_as_before() {
    let run = |locks: bool| {
        let (mut w, rod, load, push) = held_boom();
        w.set_joint_drive(rod, oil(push));
        let joints = w.moves_with(rod);
        if locks {
            w.lock_joints(&holds(&w, &joints, 0.0, 2e3)).unwrap();
        }
        for k in 0..240 {
            if k == 120 && locks {
                assert!(w.unlock_joint(joints[0]));
            }
            w.step();
        }
        w.pose(load).unwrap().position
    };
    let (locked, free) = (run(true), run(false));
    assert!((locked - free).length() < 1e-4, "{locked} and {free}");
}

/// A drum and the motor that turns it through a 30:1 gear, on a bed in free fall: the world, the bed, the drum, the
/// motor and the drum's and the motor's joints.
fn geared_drum() -> (World, [crate::BodyId; 3], [JointId; 2]) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut body = |size: DVec3, at: DVec3, spin: DVec3| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        d.angular_velocity = spin;
        w.add_body(&d).unwrap()
    };
    let bed = body(DVec3::new(2.0, 0.1, 1.0), DVec3::ZERO, DVec3::ZERO);
    let drum = body(DVec3::splat(0.5), DVec3::new(-0.5, 0.4, 0.0), DVec3::ZERO);
    let motor = body(DVec3::splat(0.1), DVec3::new(0.5, 0.4, 0.0), DVec3::ZERO);
    let hinge = JointKind::Hinge { limits: None };
    let mut join = |b, x: f64| {
        let d = joint_here(&w, hinge, bed, b, DVec3::new(x, 0.4, 0.0), DVec3::Z);
        w.add_joint(bed, b, &d).unwrap()
    };
    let (big, small) = (join(drum, -0.5), join(motor, 0.5));
    w.add_coupling(&CouplingDesc { terms: vec![(big, 30.0), (small, 1.0)] }).unwrap();
    (w, [bed, drum, motor], [big, small])
}

/// `t` N·m, whatever the rate.
fn turn(t: f64) -> Drive {
    Drive::Torque { torque: NewtonMeters::new(t), damping: NewtonMeterSecondsPerRadian::ZERO }
}

/// A drum and the motor that turns it through a 30:1 gear lock together, held by the motor's brake: 30 times its
/// torque at the drum. A load on the drum of 90 % of that stays; one of 105 % frees both. In flight and turning, the
/// lock keeps the machine's angular momentum.
#[test]
fn a_drum_locks_with_its_geared_motor() {
    let (mut w, [bed, drum, motor], [big, small]) = geared_drum();
    assert_eq!(w.moves_with(small), vec![big, small]);
    // Turned up by the motor, then its drive let go: the pair turns on.
    w.set_joint_drive(small, turn(5.0));
    for _ in 0..60 {
        w.step();
    }
    w.set_joint_drive(small, turn(0.0));
    w.step();
    let spin = |w: &World| {
        [(bed, DVec3::new(2.0, 0.1, 1.0)), (drum, DVec3::splat(0.5)), (motor, DVec3::splat(0.1))]
            .iter()
            .map(|&(b, s)| {
                let m = 7850.0 * s.x * s.y * s.z;
                let (at, (v, turn)) = (w.pose(b).unwrap().position, w.velocity(b).unwrap());
                m * ((s.x * s.x + s.y * s.y) / 12.0 * turn.z + at.cross(v).z)
            })
            .sum::<f64>()
    };
    let before = spin(&w);
    let turning = w.velocity(drum).unwrap().1.z;
    assert!(turning.abs() > 0.05, "{turning} rad/s");
    let brake = [(big, Effort::Torque(NewtonMeters::ZERO)), (small, Effort::Torque(NewtonMeters::new(20.0)))];
    w.lock_joints(&brake).unwrap();
    for _ in 0..30 {
        w.step();
    }
    assert!((spin(&w) - before).abs() < 1e-9 * 7850.0, "{before} to {}", spin(&w));
    assert!((w.velocity(drum).unwrap().1 - w.velocity(bed).unwrap().1).length() < 1e-12);
    // The drum's own drive stands for its rope: the motor's brake holds 600 N·m of it.
    let mut tries = Vec::new();
    for load in [540.0, 630.0] {
        w.set_joint_drive(big, turn(load));
        w.step();
        tries.push(w.is_locked(big));
    }
    assert_eq!(tries, [true, false], "judged as the step starts, on the drive it is given");
    assert!(!w.is_locked(small));
}

/// A brake put on the motor's shaft holds 30 times its torque at the drum: under 540 N·m of its 600 the drum stands,
/// under 630 it slips, gathering speed by the 30 N·m left over on the inertia behind it, and let off it runs away.
#[test]
fn a_brake_on_the_motor_holds_the_drum() {
    let (mut w, [bed, drum, _], [big, small]) = geared_drum();
    let rate = |w: &World| w.velocity(drum).unwrap().1.z - w.velocity(bed).unwrap().1.z;
    let grip = |t: f64| crate::JointFriction { torque: NewtonMeters::new(t), ..Default::default() };
    assert!(w.set_joint_friction(small, grip(20.0)));
    assert!(!w.set_joint_friction(small, grip(f64::NAN)));
    let after = |load: f64, w: &mut World| {
        w.set_joint_drive(big, turn(load));
        (0..60).for_each(|_| w.step());
        rate(w)
    };
    assert!(after(540.0, &mut w).abs() < 1e-9);
    // The pair's inertia as a free load finds it, slipping at 630 or braked by nothing at 30: the same 30 N·m.
    let slips = after(630.0, &mut w);
    let (mut free, _, [big, _]) = geared_drum();
    free.set_joint_drive(big, turn(30.0));
    (0..60).for_each(|_| free.step());
    assert!(slips > 1e-3 && (slips / rate(&free) - 1.0).abs() < 1e-6, "{slips} rad/s and {}", rate(&free));
    assert!(w.set_joint_friction(small, grip(0.0)));
    assert!(after(630.0, &mut w) > 15.0 * slips);
}
