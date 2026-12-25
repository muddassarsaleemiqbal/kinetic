//! A load on rams with their valves shut, in the physics world at the game's own rate: what the oil holds swings on it for as long as
//! by a finer step, and never more than it was set going (decision §1516).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing, missing_docs)]

use kn_couple::{Groups, Line, Port, apply};
use kn_math::DVec3;
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{Cylinder, HYDRAULIC_OIL, Leak, Volume};
use kn_physics::{BodyDesc, JointDesc, JointKind, JointMotion, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, CubicMetersPerSecond, Meters, Pascals, Seconds};

const HZ: u32 = 240;

/// The fastest that a block of 32 t goes in each of six seconds on its shut ram, 0.1 m wide with a metre of oil under it, set swinging
/// in the first by a push of 50 kN under a damper; each step of the world cut in `substeps`. With `two`, another beside it on a ram of
/// its own whose oil is one with the first's through a wide passage. On the machine solver or the world's own.
fn swings(substeps: usize, two: bool, machine: bool) -> [f64; 6] {
    let dt = Seconds::new(1.0 / f64::from(HZ));
    let mut world = World::new(Settings { step: dt, substeps, ..Settings::default() });
    world.set_machine_solver(machine);
    let base = Shape::cuboid(DVec3::ONE);
    let base = world.add_body(&BodyDesc::fixed(base, Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
    let mut net = Network::<f64>::default();
    let mut rams: Vec<(Port, Handle<Cylinder>, Node)> = (0..=u32::from(two))
        .map(|k| {
            let at = DVec3::new(f64::from(k) * 4.0, 2.0, 0.0);
            let block = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.6)), Material::STEEL, Pose::at(at));
            let block = world.add_body(&block).unwrap();
            let slide = JointDesc::new(JointKind::Slider { limits: None }, at - DVec3::Y, DVec3::ZERO, DVec3::Y);
            let slide = world.add_joint(base, block, &slide).unwrap();
            let cap = net.node(Domain::Hydraulic);
            let [bore, rod, stroke] = [0.1, 0.06, 1.5].map(Meters::new);
            (Port::new(slide), net.add(Cylinder::new(cap, Node::REFERENCE, bore, rod, stroke, HYDRAULIC_OIL)), cap)
        })
        .collect();
    let mut groups = Groups::new();
    if two {
        net.add(Volume::new(rams[0].2, CubicMeters::new(1e-4), HYDRAULIC_OIL));
        net.add(Leak::new(rams[0].2, rams[1].2, CubicMetersPerSecond::new(1e-2), Pascals::from_bar(1.0)));
        net.find_port_groups(true);
    }
    let mut peaks = [0.0_f64; 6];
    for (s, peak) in peaks.iter_mut().enumerate() {
        for _ in 0..HZ {
            if two {
                groups.prepare(&mut world);
            }
            for (port, ram, _) in &mut rams {
                port.sense(&world, &mut net, *ram);
            }
            net.solve(dt).unwrap();
            let mut lines: Vec<Line> = Vec::new();
            for (port, ram, _) in &rams {
                port.drive(&net, *ram, &mut lines);
            }
            if s == 0 {
                lines.iter_mut().for_each(|l| l.damping += 1.3e6);
                lines.last_mut().unwrap().effort -= 5e4;
            }
            if two {
                let at: Vec<_> = rams.iter().map(|(port, ram, _)| (ram.index(), port.joint)).collect();
                groups.couple(&mut world, net.port_groups(), &at, &mut lines);
            }
            apply(&mut world, &lines);
            world.step();
            for (port, ram, _) in &rams {
                port.settle(&world, &mut net, *ram, dt.value());
            }
            net.commit();
            let Some(JointMotion::Sliding { rate, .. }) = world.joint_motion(rams[0].0.joint) else {
                panic!("a slide")
            };
            *peak = peak.max(rate.value().abs());
        }
    }
    assert_eq!(world.on_machine_solver(), machine);
    peaks
}

/// One block on shut oil, and two on oil they share: nothing leaks and nothing rubs, so they swing on, whichever solver has them and
/// however it cuts the step; all that two lose is by the oil that goes between them. The push of the step's end alone had one still
/// within two seconds.
#[test]
fn a_block_on_shut_oil_swings_on() {
    for (substeps, two, machine) in
        [(1, false, false), (4, false, false), (1, true, false), (4, true, false), (1, false, true), (4, false, true)]
    {
        let peaks = swings(substeps, two, machine);
        println!("{substeps} a step, two {two}, machine solver {machine}: {peaks:.4?} m/s");
        let left = peaks[5] / peaks[1];
        assert!(peaks[1] > 0.05, "{peaks:?}");
        assert!(left > if two { 0.95 } else { 0.98 } && left < 1.0, "{left} of it left: {peaks:?}");
    }
}
