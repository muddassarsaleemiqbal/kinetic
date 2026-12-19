//! PER-14 in the world: a multimeter's probe on a live lamp circuit's terminal.

use kn_math::{DQuat, DVec3};
use kn_net_core::{Domain, Network, Node};
use kn_net_dc::{Battery, Lamp, Resistor, Switch};
use kn_person_body::skeleton::Side;
use kn_person_interact::probe::INPUT;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Coulombs, Ohms, Radians, Seconds, Volts, Watts};

use super::{stand, standing_on};
use crate::Person;

/// The lamp circuit of `kn-net-dc`'s DC-01 (a 12.72 V, 10 mΩ battery and a 55 W lamp behind a switch), and the
/// battery's positive terminal.
fn circuit() -> (Network<f64>, Node, kn_net_core::Handle<Switch>) {
    let mut net = Network::<f64>::default();
    let (pos, switched) = (net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let switch = net.add(Switch::new(pos, switched));
    net.add(Lamp::new(switched, Node::REFERENCE, Volts::new(12.0), Watts::new(55.0)));
    (net, pos, switch)
}

/// Reaches the terminal at `port` for 1 s and, if the arm reaches it, mates the probe's tip to it (a grasp on the
/// terminal's post); the tip's distance from the port after 0.5 s more, or none when the reach is refused.
fn probe(port: DVec3) -> Option<f64> {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let material = Material { friction: 0.7, ..Material::STEEL };
    let post =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.02)), material, Pose::at(port))).expect("post");
    world.set_group(post, 1);
    let grip = Grip { point: port, hand: DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2) };
    let step = |world: &mut World, person: &mut Person| {
        let mut posture = person.standing_posture(world, DVec3::X);
        let reached = person.reach_posture(world, Side::Right, &grip, Radians::new(0.5), &mut posture);
        person.hold(world, &posture);
        world.step();
        reached.is_ok()
    };
    let mut reached = true;
    for _ in 0..240 {
        reached &= step(&mut world, &mut person);
    }
    if !reached {
        return None;
    }
    let mate = person.grasp(&mut world, Side::Right, post, port, [550.0; 3]).expect("mate");
    for _ in 0..120 {
        step(&mut world, &mut person);
    }
    Some(mate.slip(&world))
}

/// PER-14: the standing person puts the meter's probe on the battery's terminal 0.5 m ahead, its tip on the port
/// within 3 mm, and the 10 MΩ meter then reads the network's solved voltage there: 12.72 V ± 0.1 % with the lamp off,
/// the terminal's own solved voltage with it lit; a terminal 1.5 m away is out of reach and nothing is read.
#[test]
fn per14_meter_on_a_live_terminal() {
    let port = DVec3::new(0.45, 1.25, 0.2);
    let tip = probe(port).expect("the terminal is within reach");
    let (mut net, pos, switch) = circuit();
    // The probes close the meter's input across the terminal and the battery's negative.
    let meter = net.add(Resistor::new(pos, Node::REFERENCE, INPUT));
    let dt = Seconds::new(1.0 / 60.0);
    for _ in 0..60 {
        net.step(dt).expect("step");
    }
    let read = |net: &Network<f64>| net.get(meter).expect("meter").current().value() * INPUT.value();
    let off = read(&net);
    net.get_mut(switch).expect("switch").closed = true;
    for _ in 0..600 {
        net.step(dt).expect("step");
    }
    let lit = read(&net);
    eprintln!("tip on the port within {:.2} mm; lamp off {off:.4} V, lit {lit:.4} V", tip * 1e3);
    assert!(tip < 3e-3, "{tip}");
    assert!((off / 12.72 - 1.0).abs() < 1e-3, "{off}");
    // Lit, the terminal sags by the lamp's current through the battery's own resistance, and the meter reads that.
    assert!(lit < off && (off - lit) > 0.03, "{off} {lit}");
    assert!(probe(DVec3::new(1.5, 1.25, 0.2)).is_none());
}
