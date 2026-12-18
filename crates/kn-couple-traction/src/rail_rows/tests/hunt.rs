//! RL-03 with a body: a lone wheelset on its axle boxes, free to shift and yaw, rolls on the 1:20 cone pair and
//! sways at Klingel's kinematic wavelength `2π √(r₀ s₀ / λ)`, 16.51 m (Klingel 1883; Wickens 2003, §2.2): at 5 m/s
//! its creep forces hold it to its rolling line, and its inertia barely moves the wavelength.

use kn_math::DVec3;
use kn_physics::{JointDesc, JointKind, Pose, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::{Cursor, Edge, Heading, Network};
use kn_units::Meters;

use super::wagon::{R0, S0, SET, SPIN, START, body, table};
use crate::{Axle, Rails, Wheelset};

/// The axle boxes' mass, riding on the axle: the wheel load's share of a body, carried by the wheelset alone.
const BOXES: f64 = 5_000.0;

#[test]
fn lone_wheelset_sways_at_klingel() {
    let table = table();
    let mut network = Network::new();
    let plan = kn_align::Plan::new(
        kn_align::Pose { x: Meters::new(0.0), z: Meters::new(0.0), heading: kn_units::Radians::new(0.0) },
        &[kn_align::Piece::Line { length: Meters::new(2_000.0) }],
    )
    .unwrap();
    let edge = network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(1.435)).unwrap());
    let f = network.edge(edge).unwrap().frame(Meters::new(START));
    let (tangent, up, lateral) = (DVec3::from(f.tangent), DVec3::from(f.up), DVec3::from(f.lateral));
    let start = 0.002;
    let lift = table.at(Meters::new(start)).lift.value();
    let origin = DVec3::new(f.position[0].value(), f.position[1].value(), f.position[2].value()) + lateral * start;
    let speed = 5.0;
    let v = tangent * speed;
    let mut world = World::new(Settings::default());
    let place = Pose { position: origin + up * lift, rotation: kn_math::DQuat::IDENTITY };
    let size = DVec3::new(0.4, 0.4, 2.0 * S0);
    let boxes = body(&mut world, (BOXES, size), [BOXES * 0.1, BOXES * 0.4, BOXES * 0.4], place, (v, DVec3::ZERO));
    let side = SET * (3.0 * S0 * S0 + R0 * R0) / 3.0;
    let spin = DVec3::Z * (-speed / R0);
    let set = body(&mut world, (SET, DVec3::new(2.0 * R0, 2.0 * R0, 2.0 * S0)), [side, side, SPIN], place, (v, spin));
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
    let joint = world.add_joint(boxes, set, &hinge).unwrap();
    let axle = Axle { body: set, hinge: joint, axis: DVec3::Z };
    let cursor = Cursor { edge, station: Meters::new(START), heading: Heading::Up };
    let mut wheelset = Wheelset::new(&mut world, axle, cursor).unwrap();
    let rails = Rails {
        network: &network,
        table: &table,
        head: Railhead::Dry.adhesion(),
        flange: Railhead::FlangeDry.adhesion(),
    };
    // Where the shift crosses zero going the same way, along the track: one wavelength apart.
    let mut crossings = Vec::new();
    let mut last = start;
    while crossings.len() < 4 {
        assert!(wheelset.prepare(&mut world, &rails));
        world.step();
        wheelset.finish(&world);
        let at = world.pose(set).unwrap().position - DVec3::from(f.position.map(Meters::value));
        let shift = at.dot(lateral);
        if last > 0.0 && shift <= 0.0 {
            // Back along the last step to where the shift was zero, the step's travel `v Δt` shared linearly.
            crossings.push(at.dot(tangent) - shift / (shift - last) * (speed / 240.0));
        }
        last = shift;
        assert!(at.dot(tangent) < 200.0, "no sway: crossings {crossings:?}");
    }
    let klingel = 2.0 * core::f64::consts::PI * libm::sqrt(R0 * S0 / 0.05);
    let waves: Vec<f64> = crossings.windows(2).filter_map(|p| Some(p.get(1)? - p.first()?)).collect();
    eprintln!("wavelengths {waves:?} against {klingel:.3} m");
    for wave in waves {
        assert!((wave / klingel - 1.0).abs() < 0.02, "wavelength {wave} against {klingel}");
    }
}
