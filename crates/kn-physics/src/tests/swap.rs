//! Parts taken out of a machine and put back (`world/swap.rs`).

use kn_math::{DMat3, DQuat, DVec3};
use kn_units::{Kilograms, Meters};

use super::joint_here;
use crate::World;
use crate::{
    BodyDamping, BodyDesc, BodyId, JointId, JointKind, Material, Payload, Placed, PlainBearing, Pose, Settings, Shape,
    StandIn, SwapError,
};

const ARM: DVec3 = DVec3::new(0.8, 0.06, 0.06);

/// A 2 m steel frame with a hinged arm at each corner and a drum turning on each arm's end, in no gravity: the frame,
/// the arms, the drums and the drums' hinges.
fn rig() -> (World, BodyId, Vec<BodyId>, Vec<BodyId>, Vec<JointId>) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut add = |size: DVec3, at: DVec3| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::new(at, DQuat::IDENTITY));
        d.velocity = DVec3::new(3.0, 1.0, -2.0);
        w.add_body(&d).unwrap()
    };
    let frame = add(DVec3::new(2.0, 0.1, 1.0), DVec3::ZERO);
    let corners = [(1.0, 0.7), (1.0, -0.7), (-1.0, 0.7), (-1.0, -0.7)].map(|(x, z)| DVec3::new(x, 0.0, z));
    let arms: Vec<BodyId> = corners.iter().map(|&c| add(ARM, c - DVec3::X * 0.5)).collect();
    let drums: Vec<BodyId> =
        corners.iter().map(|&c| add(DVec3::splat(0.2), c + DVec3::Z * c.z.signum() * 0.2)).collect();
    let hinge = JointKind::Hinge { limits: None };
    let mut hubs = Vec::new();
    for ((&arm, &drum), &c) in arms.iter().zip(&drums).zip(&corners) {
        let d = joint_here(&w, hinge, frame, arm, c - DVec3::X * 0.9, DVec3::Z);
        w.add_joint(frame, arm, &d).unwrap();
        let d = joint_here(&w, hinge, arm, drum, c, DVec3::Z);
        hubs.push(w.add_joint(arm, drum, &d).unwrap());
    }
    (w, frame, arms, drums, hubs)
}

/// Linear and angular momentum about the origin of every body, each a cuboid of steel, with `extra` loads.
fn momentum(w: &World, bodies: &[(BodyId, DVec3)], extra: &[(BodyId, Payload)]) -> (DVec3, DVec3) {
    let mut out = (DVec3::ZERO, DVec3::ZERO);
    let mut add = |pose: Pose, m: f64, own: DMat3, v: DVec3, spin: DVec3| {
        let r = DMat3::from_quat(pose.rotation);
        out.0 += v * m;
        out.1 += r * (own * (r.transpose() * spin)) + pose.position.cross(v * m);
    };
    for &(b, size) in bodies {
        let (Some(pose), Some((v, spin))) = (w.pose(b), w.velocity(b)) else { continue };
        let m = Material::STEEL.density.value() * size.x * size.y * size.z;
        let sq = size * size;
        let own = DVec3::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y) * (m / 12.0);
        add(pose, m, DMat3::from_diagonal(own), v, spin);
    }
    for (b, l) in extra {
        let (pose, (v, spin)) = (w.pose(*b).unwrap(), w.velocity(*b).unwrap());
        let at = pose.transform_point(l.centre);
        let carried = v + spin.cross(at - pose.position);
        add(Pose::new(at, pose.rotation), l.mass.value(), l.inertia, carried, spin);
    }
    out
}

/// A machine tumbling with its arms swinging gives its arms up for slides and loads and has them back: its linear and
/// angular momentum stay to 1e-12 both times, a payload it carries itself is untouched, and every arm and joint comes
/// back under the id it had.
#[test]
fn parts_swapped_out_and_back_keep_the_machines_momentum() {
    let (mut w, frame, arms, drums, hubs) = rig();
    let cargo = Payload::point(Kilograms::new(120.0), DVec3::new(0.3, 0.2, 0.0));
    assert!(w.set_body_payload(frame, cargo, DVec3::new(3.0, 1.0, -2.0)));
    for (k, &drum) in drums.iter().enumerate() {
        let at = w.pose(drum).unwrap().transform_point(DVec3::Y * 0.1);
        let push = DVec3::new(900.0, 2500.0 + 900.0 * f64::from(u32::try_from(k).unwrap()), 400.0);
        for _ in 0..4 {
            w.apply_force(drum, push, at);
            w.step();
        }
    }
    let sizes: Vec<(BodyId, DVec3)> = std::iter::once((frame, DVec3::new(2.0, 0.1, 1.0)))
        .chain(arms.iter().map(|&a| (a, ARM)))
        .chain(drums.iter().map(|&d| (d, DVec3::splat(0.2))))
        .collect();
    let near = |a: (DVec3, DVec3), b: (DVec3, DVec3), what: &str| {
        let off = ((a.0 - b.0).length() / b.0.length()).max((a.1 - b.1).length() / b.1.length());
        assert!(off < 1e-12, "{what} moved the momentum by {off:.1e}");
    };
    let whole = momentum(&w, &sizes, &[(frame, cargo)]);
    let energy = w.kinetic_energy().value();

    // A third of each arm on its drum's end, the rest on the frame.
    let mass = Material::STEEL.density.value() * ARM.x * ARM.y * ARM.z;
    let ends: Vec<(BodyId, Payload)> = drums
        .iter()
        .map(|&d| (d, Payload::point(Kilograms::new(mass / 3.0), DVec3::ZERO)))
        .chain(std::iter::once((frame, Payload::point(Kilograms::new(mass * 8.0 / 3.0), DVec3::ZERO))))
        .collect();
    let slide = JointKind::Slider { limits: Some([Meters::new(-0.3), Meters::new(0.3)]) };
    let up = w.pose(frame).unwrap().rotation * DVec3::Y;
    let slides: Vec<StandIn> = drums
        .iter()
        .map(|&d| StandIn {
            parent: frame,
            child: d,
            desc: joint_here(&w, slide, frame, d, w.pose(d).unwrap().position, up),
        })
        .collect();
    assert_eq!(w.swap_out(&[arms[0], frame], &ends, &slides).unwrap_err(), SwapError::NoSuchBody);
    assert_eq!(w.swap_out(&arms[..3], &ends, &slides).unwrap_err(), SwapError::BadStandIn);
    let (out, joints) = w.swap_out(&arms, &ends, &slides).unwrap();
    assert_eq!((joints.len(), w.moving_parts()), (4, (5, 4)));
    assert!(arms.iter().all(|&a| w.pose(a).is_none()) && w.body_payload(frame) == Some(cargo));
    let loads: Vec<(BodyId, Payload)> = ends.iter().copied().chain([(frame, cargo)]).collect();
    near(momentum(&w, &sizes, &loads), whole, "taking out");
    let left = w.kinetic_energy().value();
    assert!((out.energy().value() - (energy - left)).abs() < 1e-9 * energy);
    for _ in 0..30 {
        w.step();
    }

    // Each arm back from the frame's hinge to its drum, wherever the slide has it.
    let whole = momentum(&w, &sizes, &loads);
    let at = w.pose(frame).unwrap();
    let (v, spun) = w.velocity(frame).unwrap();
    let moving = |p: DVec3| v + spun.cross(p - at.position);
    let mut placed = Vec::new();
    for (k, (&arm, &drum)) in arms.iter().zip(&drums).enumerate() {
        let corner = [(1.0, 0.7), (1.0, -0.7), (-1.0, 0.7), (-1.0, -0.7)][k];
        let hinge = DVec3::new(corner.0 - 0.9, 0.0, corner.1);
        let lift = at.inverse().transform_point(w.pose(drum).unwrap().position).y;
        let turn = at.rotation * DQuat::from_rotation_z((lift / 0.9).asin());
        let end = at.transform_point(hinge) + turn * DVec3::X * 0.9;
        let middle = at.transform_point(hinge) + turn * DVec3::X * 0.4;
        placed.push(Placed { body: arm, pose: Pose::new(middle, turn), velocity: moving(middle), spin: spun });
        let old = w.pose(drum).unwrap();
        let out = old.rotation * DVec3::Z * 0.2 * corner.1.signum();
        placed.push(Placed {
            body: drum,
            pose: Pose::new(end + out, old.rotation),
            velocity: moving(end + out),
            spin: spun,
        });
    }
    let mut astray = placed.clone();
    astray[0].pose.position.y += 0.01;
    let (why, out) = w.swap_back(out, &astray).unwrap_err();
    assert_eq!(why, SwapError::BadPlace);
    w.swap_back(out, &placed).unwrap();
    let back = momentum(&w, &sizes, &[(frame, cargo)]);
    near(back, whole, "putting back");
    assert_eq!(w.moving_parts(), (9, 8));
    assert!(joints.iter().all(|&j| w.is_broken(j)) && w.body_payload(frame) == Some(cargo));
    assert!(hubs.iter().all(|&h| !w.is_broken(h) && w.joint_motion(h).is_some()), "its hinges are back");
    for _ in 0..60 {
        w.step();
    }
    near(momentum(&w, &sizes, &[(frame, cargo)]), whole, "a quarter of a second");
    assert_eq!(w.faults(), 0);
}

/// An arm the water drags on is taken out and put back: it is slowed again as it was before, `v = v₀ e^(−c t / m)`. Back,
/// it had lost its drag, which only being set again gave it.
#[test]
fn a_part_put_back_has_its_drag_again() {
    let (mut w, frame, arms, drums, hubs) = rig();
    let c = 100.0;
    let drag = BodyDamping { linear: DMat3::IDENTITY * c, ..BodyDamping::NONE };
    assert!(w.set_body_damping(arms[0], drag));
    let place = |w: &World, body: BodyId| {
        let (pose, (velocity, spin)) = (w.pose(body).unwrap(), w.velocity(body).unwrap());
        Placed { body, pose, velocity, spin }
    };
    let placed: Vec<Placed> = arms.iter().map(|&a| place(&w, a)).collect();
    let slide = JointKind::Slider { limits: None };
    let slides: Vec<StandIn> = drums
        .iter()
        .map(|&d| StandIn {
            parent: frame,
            child: d,
            desc: joint_here(&w, slide, frame, d, w.pose(d).unwrap().position, DVec3::Y),
        })
        .collect();
    let (out, _) = w.swap_out(&arms, &[], &slides).unwrap();
    w.swap_back(out, &placed).unwrap();
    let joints: Vec<JointId> = w.joints().filter(|j| !hubs.contains(j)).collect();
    for j in joints.into_iter().chain(hubs) {
        assert!(w.break_joint_now(j));
    }
    // Nothing but the water touches it.
    for other in [frame, arms[1]].into_iter().chain(drums) {
        w.ignore_contacts(arms[0], other);
    }
    let was = w.velocity(arms[0]).unwrap().0;
    for _ in 0..24 {
        w.step();
    }
    let kept = w.velocity(arms[0]).unwrap().0.length() / was.length();
    let mass = Material::STEEL.density.value() * ARM.x * ARM.y * ARM.z;
    let law = (-c * 0.1 / mass).exp();
    assert!((kept / law - 1.0).abs() < 0.01, "it kept {kept} of its speed for {law}");
}

/// What a part's joints were given comes back with it: a drum's hub in its bearing, and touching its arm past a radius.
#[test]
fn a_part_back_has_its_joints_as_they_were_given() {
    let (mut w, frame, arms, _, hubs) = rig();
    let bearing = PlainBearing { radius: Meters::new(0.02), friction: 0.12 };
    assert!(w.set_joint_bearing(hubs[0], Some(bearing)));
    assert!(w.set_joint_folding(hubs[0], Some(Meters::new(0.25))));
    let placed = arms.iter().map(|&body| {
        let (pose, (velocity, spin)) = (w.pose(body).unwrap(), w.velocity(body).unwrap());
        Placed { body, pose, velocity, spin }
    });
    let placed: Vec<Placed> = placed.collect();
    let mass = Material::STEEL.density.value() * ARM.x * ARM.y * ARM.z;
    let load = Payload::point(Kilograms::new(4.0 * mass), DVec3::ZERO);
    let (out, _) = w.swap_out(&arms, &[(frame, load)], &[]).unwrap();
    assert_eq!(w.joint_bearing(hubs[0]), None);
    w.swap_back(out, &placed).unwrap();
    assert_eq!(w.joint_bearing(hubs[0]), Some(bearing));
    assert_eq!(w.joint_folding(hubs[0]), Some(Meters::new(0.25)));
}
