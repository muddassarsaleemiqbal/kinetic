//! A closed cylinder's stiff line under a machine that stands (`kn-constraint` `substep.rs`, `mark_by_end_rate`).

use kn_math::DVec3;
use kn_units::{NewtonSecondsPerMeter, Newtons, Seconds};

use super::{ground, joint_here};
use crate::{BodyDesc, BodyId, Drive, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// An 18.8 t bed on one jack, two or four, each a rod of 662 kg on the ground whose oil pushes 6 kN less than its share
/// of the weight and falls by 2 MN for each m/s, its seals dragging 500 N: the bed sinks at `(6 − 0.5) / 2e3` =
/// 2.75 mm/s by hand. What each jack's rate reads is what it moves, both within 1 % of that. Moved on from its free
/// motion's end, where the oil had driven the falling rod out at once, the bed on one jack rose at 7.8 mm/s while its
/// jack read 2.8 mm/s down.
#[test]
fn a_jack_moves_by_the_rate_it_reads() {
    for places in [&[(0.0, 0.0)][..], &[(-1.5, 0.0), (1.5, 0.0)], &[(-1.5, -0.8), (1.5, -0.8), (-1.5, 0.8), (1.5, 0.8)]]
    {
        let (moved, reads) = sinking(places);
        assert!((reads / -2.75e-3 - 1.0).abs() < 0.01, "on {} jacks it reads {reads} m/s", places.len());
        assert!((moved / -2.75e-3 - 1.0).abs() < 0.01, "on {} jacks it moves {moved} m/s", places.len());
    }
}

/// The bed on jacks at `places` (along x and z) for 1 s: how fast the first moved over the last half, and what its
/// rate read at the end, m/s.
fn sinking(places: &[(f64, f64)]) -> (f64, f64) {
    let mut w = World::new(Settings { step: Seconds::new(1.0 / 240.0), substeps: 1, ..Settings::default() });
    let _ = ground(&mut w);
    let part = |w: &mut World, size: DVec3, at: DVec3| -> BodyId {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at))).unwrap()
    };
    let bed = part(&mut w, DVec3::new(4.0, 0.3, 2.0), DVec3::Y * 1.5);
    let jacks: Vec<_> = places
        .iter()
        .map(|&(x, z)| {
            let rod = part(&mut w, DVec3::new(0.25, 1.35, 0.25), DVec3::new(x, 0.675, z));
            let at = DVec3::new(x, 1.35, z);
            let mut d = joint_here(&w, JointKind::Slider { limits: None }, bed, rod, at, -DVec3::Y);
            d.friction.force = Newtons::new(500.0);
            w.add_joint(bed, rod, &d).unwrap()
        })
        .collect();
    let weight = 2.4 * Material::STEEL.density.value() * w.settings().gravity.length();
    let share = weight / f64::from(u32::try_from(places.len()).unwrap());
    let mut half = 0.0;
    for step in 0..240 {
        for &j in &jacks {
            // A network's line, new at each step: the same one set again would let the bed fall asleep.
            let force = Newtons::new(share - 6e3 + 1e-3 * f64::from(step % 2));
            w.set_joint_drive(j, Drive::Force { force, damping: NewtonSecondsPerMeter::new(2e6) });
        }
        w.step();
        if step == 119 {
            half = travel(&w, jacks[0]).0;
        }
    }
    let (end, rate) = travel(&w, jacks[0]);
    ((end - half) / 0.5, rate)
}

fn travel(w: &World, jack: crate::JointId) -> (f64, f64) {
    match w.joint_motion(jack).unwrap() {
        JointMotion::Sliding { travel, rate } => (travel.value(), rate.value()),
        JointMotion::Turning { .. } => unreachable!(),
    }
}
