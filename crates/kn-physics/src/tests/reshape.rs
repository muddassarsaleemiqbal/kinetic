//! Bodies of several parts ([`crate::Parts`]): what they touch, and their parts cut away while the world runs.

use kn_math::{DMat3, DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonsPerMeter};

use super::sixtieth;
use crate::{
    Assembly, BodyDesc, BodyId, Drive, Effort, JointDesc, JointFriction, JointKind, JointMotion, Material, Mount,
    Mounting, Part, Piece, Pose, Settings, Shape, World,
};

/// Boxes of steel of these sizes at these places.
fn boxes(list: &[(DVec3, DVec3)]) -> Assembly {
    let part = |&(size, at): &(DVec3, DVec3)| (Part::new(Shape::cuboid(size), at), Material::STEEL);
    Assembly::of(&list.iter().map(part).collect::<Vec<_>>()).unwrap()
}

/// Where a made body's parts' frame stands moving at `velocity`, spinning at `spin`.
fn like(at: Pose, (velocity, spin): (DVec3, DVec3)) -> BodyDesc {
    let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::STEEL, at);
    (desc.velocity, desc.angular_velocity) = (velocity, spin);
    desc
}

/// A floor of 100 slabs laid edge to edge.
fn paved(w: &mut World) -> BodyId {
    let slab = DVec3::new(0.6, 1.0, 0.6);
    let place = |i: u32| 0.6 * (f64::from(i) + 0.5) - 3.0;
    let slabs = (0..10).flat_map(|i| (0..10).map(move |j| (slab, DVec3::new(place(i), 0.0, place(j)))));
    let fixed = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::IDENTITY);
    w.add_assembly(&boxes(&slabs.collect::<Vec<_>>()), &fixed).unwrap().0
}

/// A crate sliding across the slabs' joints never catches on one: it stops where it does on a plain box.
#[test]
fn a_crate_slides_over_laid_slabs_as_over_one() {
    let ends = [false, true].map(|slabs| {
        let mut w = World::new(Settings::default());
        if slabs {
            paved(&mut w);
        } else {
            let block = Shape::cuboid(DVec3::new(6.0, 1.0, 6.0));
            w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::IDENTITY)).unwrap();
        }
        let size = DVec3::new(0.5, 0.4, 0.5);
        let mut desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::new(-2.0, 0.7, 0.1)));
        desc.velocity = DVec3::X * 4.0;
        let body = w.add_body(&desc).unwrap();
        for _ in 0..120 {
            sixtieth(&mut w);
        }
        w.pose(body).unwrap()
    });
    let [plain, laid] = ends;
    assert!(plain.position.x > -1.0, "{plain:?}");
    assert!((laid.position - plain.position).length() < 1e-4, "{laid:?} against {plain:?}");
    assert!(laid.rotation.dot(plain.rotation).abs() > 1.0 - 1e-9);
}

/// A sledge of a deck with a narrow keel 10 mm under it stands on its keel, though the deck's own corners are found within reach of the floor
/// all round the keel's.
#[test]
fn a_keel_a_little_under_its_deck_bears_it() {
    let mut w = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(6.0, 1.0, 6.0));
    w.add_body(&BodyDesc::fixed(floor, Material::STEEL, Pose::IDENTITY)).unwrap();
    let parts = [(DVec3::new(2.0, 0.1, 0.2), DVec3::Y * 0.05), (DVec3::new(2.4, 0.2, 1.0), DVec3::Y * 0.11)];
    let still = (DVec3::ZERO, DVec3::ZERO);
    let (sledge, _) = w.add_assembly(&boxes(&parts), &like(Pose::at(DVec3::Y * 0.5), still)).unwrap();
    let before = w.pose(sledge).unwrap().position.y;
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let sunk = before - w.pose(sledge).unwrap().position.y;
    assert!(sunk.abs() < 5e-4, "sunk {sunk} m");
}

/// A table of a top and four legs stands on its feet with a crate on it, and a ball rolls through between its legs:
/// the box round it is not its shape.
#[test]
fn a_ball_rolls_between_a_tables_legs() {
    let mut w = World::new(Settings::default());
    paved(&mut w);
    let mut parts = vec![(DVec3::new(1.2, 0.05, 0.8), DVec3::Y * 0.725)];
    for (x, z) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        parts.push((DVec3::new(0.06, 0.7, 0.06), DVec3::new(0.55 * x, 0.35, 0.35 * z)));
    }
    let still = (DVec3::ZERO, DVec3::ZERO);
    let (table, _) = w.add_assembly(&boxes(&parts), &like(Pose::at(DVec3::Y * 0.5), still)).unwrap();
    let load = Shape::cuboid(DVec3::splat(0.3));
    let crate_ = w.add_body(&BodyDesc::dynamic(load, Material::STEEL, Pose::at(DVec3::Y * 1.4))).unwrap();
    let ball = Shape::Sphere { radius: Meters::new(0.1) };
    let mut rolling = BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::new(-2.0, 0.6, 0.0)));
    (rolling.velocity, rolling.angular_velocity) = (DVec3::X * 2.0, DVec3::Z * -20.0);
    let ball = w.add_body(&rolling).unwrap();
    let before = w.pose(table).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    let (table, load, ball) = (w.pose(table).unwrap(), w.pose(crate_).unwrap(), w.pose(ball).unwrap());
    assert!((table.position - before.position).length() < 1e-3, "{table:?} from {before:?}");
    assert!((load.position.y - 1.4).abs() < 1e-3, "{load:?}");
    assert!((ball.position.x - 2.0).abs() < 0.05 && ball.position.z.abs() < 1e-3, "{ball:?}");
}

/// The linear momentum, the angular momentum about the origin and the kinetic energy of bodies made of these.
fn motion(w: &World, bodies: &[(BodyId, &Assembly)]) -> (DVec3, DVec3, f64) {
    let (mut p, mut l, mut e) = (DVec3::ZERO, DVec3::ZERO, 0.0);
    for &(id, made) in bodies {
        let (pose, (v, spin), m) = (w.pose(id).unwrap(), w.velocity(id).unwrap(), made.mass.value());
        let r = DMat3::from_quat(pose.rotation);
        let at = pose.transform_point(made.centre);
        let v = v + spin.cross(at - pose.position);
        let own = r * made.inertia * r.transpose() * spin;
        p += v * m;
        l += at.cross(v * m) + own;
        e += 0.5 * (m * v.length_squared() + spin.dot(own));
    }
    (p, l, e)
}

/// STR-09 for one body: an L of a beam and an end plate, tumbling in flight, loses the plate. What is left keeps its
/// origin and axes, its centre of mass no longer there; both go on with the whole's momentum and energy, to 1e-12, and
/// hold them as they tumble, and a save made then goes on bit for bit.
#[test]
fn a_part_cut_off_in_flight_takes_its_share_of_the_motion() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let list = [(DVec3::new(2.0, 0.1, 0.1), DVec3::ZERO), (DVec3::new(0.1, 0.6, 0.4), DVec3::new(1.05, 0.25, 0.0))];
    let whole = boxes(&list);
    let start = Pose::new(DVec3::new(0.0, 5.0, 0.0), DQuat::from_rotation_x(0.3));
    let (body, frame) = w.add_assembly(&whole, &like(start, (DVec3::Z * 10.0, DVec3::new(1.0, 5.0, 2.0)))).unwrap();
    for _ in 0..7 {
        w.step();
    }
    // The parts in the body's own axes.
    let back = frame.inverse();
    let mine = |k: usize| {
        let (size, at) = list[k];
        let part = Part::new(Shape::cuboid(size), back.transform_point(at)).turned(back.rotation);
        Assembly::of(&[(part, Material::STEEL)]).unwrap()
    };
    let (own, _) = whole.settled();
    let (beam, plate) = (mine(0), mine(1));
    let before = motion(&w, &[(body, &own)]);
    let pieces = [Piece { made: plate.clone(), joints: Vec::new() }];
    let off = w.split_body(body, &beam, &pieces).unwrap()[0];
    let plate = plate.settled().0;
    let same = |w: &World, near: f64| {
        let after = motion(w, &[(body, &beam), (off, &plate)]);
        assert!((after.0 - before.0).length() < near * before.0.length(), "{after:?} from {before:?}");
        assert!((after.1 - before.1).length() < near * before.1.length(), "{after:?} from {before:?}");
        assert!((after.2 / before.2 - 1.0).abs() < near, "{after:?} from {before:?}");
    };
    same(&w, 1e-12);
    // Apart, so that their cut faces do not rub.
    w.ignore_contacts(body, off);
    let mut kept = World::restore(&w.save().unwrap()).unwrap();
    for _ in 0..240 {
        w.step();
        kept.step();
    }
    same(&w, 1e-6);
    for b in [body, off] {
        assert_eq!(w.pose(b).unwrap().position.to_array().map(f64::to_bits), {
            kept.pose(b).unwrap().position.to_array().map(f64::to_bits)
        });
    }
}

/// A beam hung by one end, its far half cut away while it hangs still, swings as a half beam hung there from the
/// start does, though its own origin stays at the whole one's middle.
#[test]
fn a_beam_cut_short_swings_as_a_short_beam() {
    let half = |at: f64| (DVec3::new(1.0, 0.1, 0.1), DVec3::X * at);
    let (long, near, far) = (boxes(&[half(-0.5), half(0.5)]), boxes(&[half(-0.5)]), boxes(&[half(0.5)]));
    let hung = |made: &Assembly, centre: f64| {
        let mut w = World::new(Settings::default());
        let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::X * -1.2));
        let wall = w.add_body(&wall).unwrap();
        let (beam, frame) = w.add_assembly(made, &like(Pose::IDENTITY, (DVec3::ZERO, DVec3::ZERO))).unwrap();
        assert!((frame.position.x - centre).abs() < 1e-12);
        let end = frame.inverse().transform_point(DVec3::X * -1.0);
        w.add_joint(wall, beam, &JointDesc::new(JointKind::Ball, DVec3::X * 0.2, end, DVec3::X)).unwrap();
        (w, beam)
    };
    let (mut cut, beam) = hung(&long, 0.0);
    let off = cut.split_body(beam, &near, &[Piece { made: far, joints: Vec::new() }]).unwrap()[0];
    cut.remove_body(off);
    let (mut short, stub) = hung(&near, -0.5);
    let tip = DVec3::X * 0.5;
    let mut lowest = 0.0;
    for k in 0..480 {
        cut.step();
        short.step();
        let (a, b) = (cut.pose(beam).unwrap(), short.pose(stub).unwrap());
        // The short beam's far end, from each one's origin.
        let (a, b) = (a.position, b.transform_point(tip));
        assert!((a - b).length() < 1e-6, "step {k}: {a} against {b}");
        lowest = kn_math::det::min(lowest, a.y);
    }
    assert!(lowest < -0.99, "{lowest}");
}

/// A cart's rear breaks off with the wheel driven on it: the wheel goes with it, by the same joint, at its angle after
/// several turns, its motor still turning it, and the front keeps its own.
#[test]
fn a_joint_goes_with_the_part_it_is_on() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (rear, front) = ((DVec3::new(1.0, 0.1, 0.4), DVec3::X * -0.5), (DVec3::new(1.0, 0.1, 0.4), DVec3::X * 0.5));
    let (cart, _) =
        w.add_assembly(&boxes(&[rear, front]), &like(Pose::IDENTITY, (DVec3::X * 3.0, DVec3::ZERO))).unwrap();
    let hinge = |w: &mut World, x: f64| {
        let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(0.2) };
        let turn = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(x, -0.3, 0.0), turn));
        desc.velocity = DVec3::X * 3.0;
        let wheel = w.add_body(&desc).unwrap();
        let axle = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(x, -0.3, 0.0), DVec3::ZERO, DVec3::Z);
        let axle = JointDesc { frame_child: turn.conjugate() * axle.frame_parent, ..axle };
        let joint = w.add_joint(cart, wheel, &axle).unwrap();
        let drive = Drive::Torque { torque: NewtonMeters::new(20.0), damping: NewtonMeterSecondsPerRadian::new(1.0) };
        w.set_joint_drive(joint, drive);
        (wheel, joint)
    };
    let (aft, fore) = (hinge(&mut w, -0.8), hinge(&mut w, 0.8));
    for _ in 0..480 {
        w.step();
    }
    let angle = |w: &World, j| match w.joint_motion(j) {
        Some(JointMotion::Turning { angle, .. }) => angle.value(),
        other => panic!("{other:?}"),
    };
    let before = [angle(&w, aft.1), angle(&w, fore.1)];
    assert!(before[0] > 10.0, "{before:?}");
    let pieces = [Piece { made: boxes(&[rear]), joints: vec![aft.1] }];
    let off = w.split_body(cart, &boxes(&[front]), &pieces).unwrap()[0];
    assert!(!w.is_broken(aft.1) && !w.is_broken(fore.1));
    for (j, was) in [(aft.1, before[0]), (fore.1, before[1])] {
        assert!((angle(&w, j) - was).abs() < 1e-9, "{} from {was}", angle(&w, j));
    }
    for _ in 0..240 {
        w.step();
    }
    let turned = angle(&w, aft.1) - before[0];
    assert!(turned > 10.0, "{turned}");
    // Each wheel stays on its own part.
    for (part, wheel, at) in [(off, aft.0, DVec3::new(-0.3, -0.3, 0.0)), (cart, fore.0, DVec3::new(0.8, -0.3, 0.0))] {
        let (p, q) = (w.pose(part).unwrap(), w.pose(wheel).unwrap());
        let here = p.inverse().transform_point(q.position);
        assert!((here.abs() - at.abs()).length() < 1e-6, "{here}");
    }
}

/// What a joint was given goes with it to the part cut off: a hinge locked when the cut is made turns there again, and is no
/// weld; one that lets its two bodies touch past a radius still does; and an engine on two mounts still hangs on the two.
#[test]
fn a_joint_keeps_what_it_was_given_on_the_part_it_is_on() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (rear, front) = ((DVec3::new(1.0, 0.1, 0.4), DVec3::X * -0.5), (DVec3::new(1.0, 0.1, 0.4), DVec3::X * 0.5));
    let (cart, _) = w.add_assembly(&boxes(&[rear, front]), &like(Pose::IDENTITY, (DVec3::ZERO, DVec3::ZERO))).unwrap();
    let block = Shape::cuboid(DVec3::splat(0.1));
    let flap = w.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(DVec3::X * -1.2))).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::X * -1.1, DVec3::X * 0.1, DVec3::Z);
    let torque = NewtonMeters::new(5.0);
    let hinge = hinge.with_friction(JointFriction { torque, ..JointFriction::default() });
    let hinge = w.add_joint(cart, flap, &hinge).unwrap();
    assert!(w.set_joint_folding(hinge, Some(Meters::new(0.3))));
    let engine = w.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(DVec3::new(-0.5, 0.3, 0.0)))).unwrap();
    let stiffness = [NewtonsPerMeter::new(1e5); 3];
    let mounts = [-0.05, 0.05].map(|x| Mount { at: DVec3::new(-0.5 + x, 0.2, 0.0), stiffness, ..Mount::default() });
    let mounting = w.add_mounting(cart, engine, &Mounting::new(&mounts).unwrap()).unwrap();
    w.step();
    w.lock_joint(hinge, Effort::Torque(torque)).unwrap();
    let pieces = [Piece { made: boxes(&[rear]), joints: vec![hinge, mounting] }];
    w.split_body(cart, &boxes(&[front]), &pieces).unwrap();
    assert_eq!(w.joint_folding(hinge), Some(Meters::new(0.3)));
    assert_eq!(w.mount_forces(mounting).len(), 2);
    let turned = |w: &World| match w.joint_motion(hinge) {
        Some(JointMotion::Turning { angle, .. }) => angle.value(),
        other => panic!("{other:?}"),
    };
    let before = turned(&w);
    w.set_joint_drive(hinge, Drive::Torque { torque: torque * 4.0, damping: NewtonMeterSecondsPerRadian::new(0.0) });
    for _ in 0..24 {
        w.step();
    }
    assert!(turned(&w) - before > 0.05, "the flap turned by {}", turned(&w) - before);
}

/// Parts thinner than a real part, or a mass no material has, are refused and counted, and nothing changes.
#[test]
fn parts_that_do_not_exist_are_refused() {
    let mut w = World::new(Settings::default());
    let sound = boxes(&[(DVec3::splat(0.2), DVec3::ZERO)]);
    let thin = boxes(&[(DVec3::splat(0.2), DVec3::ZERO), (DVec3::new(0.2, 0.001, 0.2), DVec3::Y)]);
    let still = like(Pose::IDENTITY, (DVec3::ZERO, DVec3::ZERO));
    assert!(w.add_assembly(&thin, &still).is_err());
    let (body, _) = w.add_assembly(&sound, &still).unwrap();
    let refused = w.refused();
    let heavy = Assembly { mass: kn_units::Kilograms::new(1e6), ..sound.clone() };
    assert!(!w.reshape(body, &thin) && !w.reshape(body, &heavy));
    assert!(w.split_body(body, &sound, &[Piece { made: thin, joints: Vec::new() }]).is_none());
    assert_eq!((w.refused(), w.parts(body)), (refused + 3, Some(&sound.settled().0.parts)));
    assert_eq!(w.bodies().count(), 1);
}

/// A round box thrown down tumbles to rest on a face at its half height, and a ball it is all radius rolls as a ball does.
#[test]
fn a_round_box_comes_to_rest_and_an_all_round_one_rolls() {
    let mut w = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    w.add_body(&BodyDesc::fixed(floor, Material::STEEL, Pose::at(DVec3::Y * -0.5))).unwrap();
    let h = DVec3::new(0.3, 0.1, 0.2);
    let cushion = Shape::RoundBox { half_extents: h, radius: Meters::new(0.04) };
    let tilt = DQuat::from_rotation_z(0.7) * DQuat::from_rotation_x(0.4);
    let mut thrown = BodyDesc::dynamic(cushion, Material::WOOD, Pose::new(DVec3::new(-4.0, 1.0, 0.0), tilt));
    thrown.angular_velocity = DVec3::new(2.0, 1.0, -3.0);
    let cushion = w.add_body(&thrown).unwrap();
    let r = Meters::new(0.15);
    let rolling = |w: &mut World, z: f64, shape: Shape| {
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(-2.0, 0.15, z)));
        (desc.velocity, desc.angular_velocity) = (DVec3::X, DVec3::Z * (-1.0 / 0.15));
        w.add_body(&desc).unwrap()
    };
    let ball = rolling(&mut w, 2.0, Shape::Sphere { radius: r });
    let round = rolling(&mut w, -2.0, Shape::RoundBox { half_extents: DVec3::splat(0.15), radius: r });
    for _ in 0..240 {
        sixtieth(&mut w);
    }
    let pose = w.pose(cushion).unwrap();
    let up = (pose.rotation.conjugate() * DVec3::Y).abs();
    assert!(up.max_element() > 1.0 - 1e-6, "{up}");
    assert!((pose.position.y - up.dot(h)).abs() < 1e-3, "{pose:?}");
    let (v, spin) = w.velocity(cushion).unwrap();
    assert!(v.length() + spin.length() < 1e-3);
    let (a, b) = (w.pose(ball).unwrap().position, w.pose(round).unwrap().position);
    assert!((a.x - 2.0).abs() < 0.02 && (a.x - b.x).abs() < 1e-3 && (b.z + 2.0).abs() < 1e-3, "{a} against {b}");
}
