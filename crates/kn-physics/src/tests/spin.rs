//! A shaft spinning on its own axis does not split the world's steps (`world/step.rs`, `turning`; `kn-articulation`,
//! `Link::spins_on_its_axis`).

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use super::{ground, joint_here};
use crate::{BodyDesc, Drive, JointKind, Material, Pose, Settings, Shape, World};

/// A 1 t steel frame hung as a pendulum from a fixed post, and on it, on a hinge about world z, a steel `shape`
/// placed `offset` from its hinge (in its own axes, its x along the hinge), driven by 5 N·m, at `height`. Stepped 1 s
/// at the default 240 Hz with one substep; the most substeps a step took and the shaft's own spin about z, rad/s.
fn spun(shape: Shape, offset: DVec3, height: f64) -> (usize, f64) {
    spun_with(shape, offset, height, None)
}

/// [`spun`], with an external row on the rotor (`row`: its point from the hub, world, and its moment): a force along
/// world x of no size, so it changes no motion, only what the rotor's turn is read by.
fn spun_with(shape: Shape, offset: DVec3, height: f64, row: Option<(DVec3, DVec3)>) -> (usize, f64) {
    let mut w = World::new(Settings::default());
    ground(&mut w);
    let post = Shape::cuboid(DVec3::splat(0.2));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * 3.0))).unwrap();
    let frame = Shape::cuboid(DVec3::new(0.5, 1.6, 0.16));
    let frame = w.add_body(&BodyDesc::dynamic(frame, Material::STEEL, Pose::at(DVec3::new(0.0, 2.2, 0.0)))).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, frame, DVec3::Y * 3.0, DVec3::Z);
    w.add_joint(post, frame, &d).unwrap();
    let hub = DVec3::new(0.0, height, 0.45);
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let rotor = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(hub + turn * offset, turn))).unwrap();
    w.set_group(rotor, 1);
    w.set_group(frame, 1);
    let d = joint_here(&w, JointKind::Hinge { limits: None }, frame, rotor, hub, DVec3::Z);
    let shaft = w.add_joint(frame, rotor, &d).unwrap();
    if let Some((point, moment)) = row {
        let side = crate::RowSide::Body { body: rotor, force: DVec3::X, point: hub + point, moment };
        let none = crate::ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        w.add_external_row(&[side], none).unwrap();
    }
    let torque = Drive::Torque { torque: NewtonMeters::new(5.0), damping: NewtonMeterSecondsPerRadian::new(0.0) };
    let mut most = 0;
    for _ in 0..240 {
        w.set_joint_drive(shaft, torque);
        w.step();
        most = most.max(w.substeps_last());
    }
    (most, w.velocity(rotor).map_or(f64::NAN, |v| v.1.z))
}

/// A rotor 0.1 m across and 0.2 m long on its own axis, driven by 5 N·m for 1 s, spins up to `τ t / I` (`I = m r² /
/// 2`, 12.3 kg: 0.0154 kg·m², 324 rad/s) within 1e-6 while its frame swings, and the world keeps its one substep a
/// step, though a joint turning that fast once split them. The same rotor touching the ground on its rim keeps
/// them too: its rim meets the ground where the normal through its axle does, whatever its angle (spike W). A bar
/// turning about one end at the same speed still splits them: its turn enters its frame's dynamics.
#[test]
fn a_rotor_spinning_on_its_axis_does_not_split_the_steps() {
    let rotor = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
    let (most, spin) = spun(rotor, DVec3::ZERO, 1.0);
    assert_eq!(most, 1, "split to {most} substeps");
    let m = core::f64::consts::PI * 0.05 * 0.05 * 0.2 * Material::STEEL.density.value();
    let expected = 5.0 / (0.5 * m * 0.05 * 0.05);
    assert!((spin / expected - 1.0).abs() < 1e-6, "{spin} rad/s, expected {expected}");
    let (touching, _) = spun(rotor, DVec3::ZERO, 0.049);
    assert_eq!(touching, 1, "touching the ground on its rim: {touching} substeps");
    let bar = Shape::cuboid(DVec3::new(0.04, 0.04, 0.2));
    let (bar, _) = spun(bar, DVec3::new(0.0, 0.0, 0.1), 1.0);
    assert!(bar > 1, "a bar turning about its end: {bar} substeps");
}

/// A free gyroscope precesses at `m g ℓ / (I_s ω)` (the fast top; Young and Freedman, *University Physics*, section
/// 10.7; Goldstein, *Classical Mechanics*, 3rd ed., section 5.7): a 10 kg steel-density disc 0.15 m in radius,
/// spinning at 400 rad/s on its axle in a gimbal (yaw about the vertical, then pitch about the horizontal, each gimbal
/// 0.5 kg with its centre on its pivot), its centre 25 mm out from the pitch pivot along its axle and raised 0.1 rad,
/// released from rest in yaw. Over 2 s at the default 240 Hz its yaw advances at the rate 0.0545 rad/s within
/// 0.5 % (the nutation it starts with lags it by about `Ω / ν`, under 0.01 %), and its energy never rises above its
/// start's by more than 1e-6 of it. The rotor is a spinning leaf: its angle splits no step, and its wobble on the
/// pitch gimbal bounds the free motion's step (spike W measured 0.00075 % and no gain at all).
#[test]
fn a_free_gyroscope_precesses_at_m_g_l_over_i_omega() {
    let mut w = World::new(Settings::default());
    let pivot = DVec3::new(0.0, 2.0, 0.0);
    let post = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::splat(0.05)),
            Material::STEEL,
            Pose::at(pivot - DVec3::Y * 0.2),
        ))
        .unwrap();
    let small = Shape::cuboid(DVec3::splat(0.04));
    let half_kg =
        Material { density: kn_units::KilogramsPerCubicMeter::new(0.5 / 0.04_f64.powi(3)), ..Material::STEEL };
    let yaw = w.add_body(&BodyDesc::dynamic(small, half_kg, Pose::at(pivot))).unwrap();
    let pitch = w.add_body(&BodyDesc::dynamic(small, half_kg, Pose::at(pivot))).unwrap();
    for b in [post, yaw, pitch] {
        w.set_group(b, 1);
    }
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, yaw, pivot, DVec3::Y);
    let yaw_joint = w.add_joint(post, yaw, &d).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, yaw, pitch, pivot, DVec3::Z);
    w.add_joint(yaw, pitch, &d).unwrap();
    let (r, thick, lever, raise) = (0.15, 0.02, 0.025, 0.1_f64);
    let disc_kg = 10.0;
    let rho = disc_kg / (core::f64::consts::PI * r * r * thick);
    let axle = DVec3::new(raise.cos(), raise.sin(), 0.0);
    let centre = pivot + axle * lever;
    let shape = Shape::Cylinder { half_length: Meters::new(thick / 2.0), radius: Meters::new(r) };
    let spin = 400.0;
    let mut desc = BodyDesc::dynamic(
        shape,
        Material { density: kn_units::KilogramsPerCubicMeter::new(rho), ..Material::STEEL },
        Pose::new(centre, DQuat::from_rotation_arc(DVec3::X, axle)),
    );
    desc.angular_velocity = axle * spin;
    let disc = w.add_body(&desc).unwrap();
    w.set_group(disc, 1);
    let d = joint_here(&w, JointKind::Hinge { limits: None }, pitch, disc, centre, axle);
    w.add_joint(pitch, disc, &d).unwrap();
    let energy = |w: &World| {
        let height: f64 = [(yaw, 0.5), (pitch, 0.5), (disc, disc_kg)]
            .iter()
            .map(|&(b, m)| m * 9.806_65 * w.pose(b).unwrap().position.y)
            .sum();
        w.kinetic_energy().value() + height
    };
    let e0 = energy(&w);
    let mut rise: f64 = 0.0;
    for _ in 0..120 {
        sixtieth(&mut w);
        rise = rise.max(energy(&w) - e0);
    }
    let Some(crate::JointMotion::Turning { angle, .. }) = w.joint_motion(yaw_joint) else { panic!("no yaw") };
    let i_s = 0.5 * disc_kg * r * r;
    let expected = disc_kg * 9.806_65 * lever / (i_s * spin);
    let rate = angle.value().abs() / 2.0;
    assert!((rate / expected - 1.0).abs() < 5e-3, "precessed at {rate} rad/s, expected {expected}");
    assert!(rise < 1e-6 * e0.abs(), "its energy rose {rise} J of {e0}");
}

/// A disc spinning at 400 rad/s on a hinge with stops at ±2 rad never passes a stop by more than 0.05 rad and comes to
/// rest against it: a hinge with stops reads its angle, so it is no spinning shaft and its steps stay short (spike W:
/// 6.7e-11 rad).
#[test]
fn a_spinning_hinge_does_not_pass_its_stop() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let at = DVec3::new(0.0, 2.0, 0.0);
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(at + DVec3::X)))
        .unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.01), radius: Meters::new(0.15) };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
    desc.angular_velocity = DVec3::X * 400.0;
    let disc = w.add_body(&desc).unwrap();
    let limits = Some([kn_units::Radians::new(-2.0), kn_units::Radians::new(2.0)]);
    let d = joint_here(&w, JointKind::Hinge { limits }, post, disc, at, DVec3::X);
    let joint = w.add_joint(post, disc, &d).unwrap();
    let mut most: f64 = 0.0;
    for _ in 0..60 {
        sixtieth(&mut w);
        let Some(crate::JointMotion::Turning { angle, .. }) = w.joint_motion(joint) else { panic!("no hinge") };
        most = most.max(angle.value().abs());
    }
    let Some(crate::JointMotion::Turning { rate, .. }) = w.joint_motion(joint) else { panic!("no hinge") };
    assert!(most < 2.05, "the disc reached {most} rad against its 2 rad stop");
    assert!(rate.value().abs() < 1e-3, "the disc still turns at {} rad/s", rate.value());
}

/// A rotor hinged straight to a fixed frame is a tree of one link, and a leaf spinning on its own axis as much as one
/// on a carrier: nothing reads its angle, so it keeps the world's one substep a step (#81: scene I's two pump rotors,
/// each its own tree, split 289 of 480 steps once they passed 60 rad/s). Driven by 5 N·m for 1 s it spins up to
/// `τ t / I` within 1e-6, as on a swinging frame.
#[test]
fn a_rotor_hinged_to_the_world_does_not_split_the_steps() {
    let mut w = World::new(Settings::default());
    let at = DVec3::new(0.0, 1.0, 0.0);
    let frame = Shape::cuboid(DVec3::splat(0.2));
    let frame = w.add_body(&BodyDesc::fixed(frame, Material::STEEL, Pose::at(at - DVec3::X * 0.4))).unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
    let rotor = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, frame, rotor, at, DVec3::X);
    let shaft = w.add_joint(frame, rotor, &d).unwrap();
    let torque = Drive::Torque { torque: NewtonMeters::new(5.0), damping: NewtonMeterSecondsPerRadian::new(0.0) };
    let mut most = 0;
    for _ in 0..240 {
        w.set_joint_drive(shaft, torque);
        w.step();
        most = most.max(w.substeps_last());
    }
    let m = core::f64::consts::PI * 0.05 * 0.05 * 0.2 * Material::STEEL.density.value();
    let expected = 5.0 / (0.5 * m * 0.05 * 0.05);
    let spin = w.velocity(rotor).map_or(f64::NAN, |v| v.1.x);
    assert!(expected > 300.0, "the rotor must pass the split's 60 rad/s: {expected}");
    assert_eq!(most, 1, "split to {most} substeps");
    assert!((spin / expected - 1.0).abs() < 1e-6, "{spin} rad/s, expected {expected}");
}

/// A free disc (steel, 0.15 m in radius, 0.02 m thick) spinning at 400 rad/s about its axis with 2 rad/s across it,
/// in no gravity and touching nothing, is a torque-free symmetric top: its axis cones about its fixed angular momentum
/// `L` at `|L| / I_t` at a fixed angle (Goldstein, *Classical Mechanics*, 3rd ed., section 5.6). Only the motion
/// across its axis changes what it presents, so it keeps one substep a step, and over 1 s its momentum holds to 1e-9,
/// its energy never rises by more than 1e-9 of it, its axis keeps its angle to `L` to 1e-6 rad, and its cone turns
/// at `|L| / I_t` within 1e-6 (795 rad in the second; measured 4.7e-7).
#[test]
fn a_free_spinning_disc_cones_as_a_torque_free_top_without_splitting_the_steps() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (r, thick) = (0.15, 0.02_f64);
    let shape = Shape::Cylinder { half_length: Meters::new(thick / 2.0), radius: Meters::new(r) };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 5.0, 0.0)));
    desc.angular_velocity = DVec3::new(400.0, 2.0, 0.0);
    let disc = w.add_body(&desc).unwrap();
    let m = core::f64::consts::PI * r * r * thick * Material::STEEL.density.value();
    let (i_s, i_t) = (0.5 * m * r * r, m * (3.0 * r * r + thick * thick) / 12.0);
    let momentum = |w: &World| {
        let p = w.pose(disc).unwrap();
        let om = p.rotation.inverse() * w.velocity(disc).unwrap().1;
        p.rotation * DVec3::new(i_s * om.x, i_t * om.y, i_t * om.z)
    };
    let (l0, e0) = (momentum(&w), w.kinetic_energy().value());
    let axis = |w: &World| w.pose(disc).unwrap().rotation * DVec3::X;
    let angle0 = axis(&w).angle_between(l0);
    // The cone turns 3.3 rad a step, so each step's turn is read against the expected one, the difference wrapped.
    let a_step = l0.length() / i_t * w.settings().step.value();
    let (mut most, mut rise, mut drift, mut behind) = (0, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut last = (axis(&w) - l0.normalize() * axis(&w).dot(l0.normalize())).normalize();
    for _ in 0..240 {
        w.step();
        most = most.max(w.substeps_last());
        rise = rise.max(w.kinetic_energy().value() - e0);
        drift = drift.max((axis(&w).angle_between(l0) - angle0).abs());
        let across = (axis(&w) - l0.normalize() * axis(&w).dot(l0.normalize())).normalize();
        let turned = last.cross(across).dot(l0.normalize()).atan2(last.dot(across));
        let off = turned - a_step;
        behind += off - core::f64::consts::TAU * (off / core::f64::consts::TAU).round();
        last = across;
    }
    let held = (momentum(&w) - l0).length() / l0.length();
    assert_eq!(most, 1, "split to {most} substeps");
    assert!(held < 1e-9, "its momentum moved {held} of itself");
    assert!(rise < 1e-9 * e0, "its energy rose {rise} J of {e0}");
    assert!(drift < 1e-6, "its axis's angle to L moved {drift} rad");
    let total = l0.length() / i_t;
    assert!(behind.abs() < 1e-6 * total, "the cone is {behind} rad off |L| t / I_t = {total} rad");
}

/// A free box of three different sides spinning at 400 rad/s about its longest still splits the steps: its inertia
/// turns with it, so its spin is no cyclic angle.
#[test]
fn a_free_spinning_box_still_splits_the_steps() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut desc = BodyDesc::dynamic(
        Shape::cuboid(DVec3::new(0.4, 0.2, 0.1)),
        Material::STEEL,
        Pose::at(DVec3::new(0.0, 5.0, 0.0)),
    );
    desc.angular_velocity = DVec3::new(400.0, 0.0, 0.0);
    w.add_body(&desc).unwrap();
    w.step();
    assert!(w.substeps_last() > 1, "{} substeps", w.substeps_last());
}

/// A free wheel (steel, 0.3 m in radius, 0.2 m wide) rolling upright on its tread at `speed` m/s for 1 s at
/// `substeps` a 240 Hz step: the most substeps a step took, its lean from upright (rad), its sideways speed and its
/// slip `|v + ω × r|` (m/s).
fn rolled(speed: f64, substeps: usize) -> (usize, f64, f64, f64) {
    let mut w = World::new(Settings { substeps, ..Settings::default() });
    ground(&mut w);
    let (r, half) = (0.3, 0.1);
    let shape = Shape::Cylinder { half_length: Meters::new(half), radius: Meters::new(r) };
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(0.0, r - 1e-4, 0.0), turn));
    desc.velocity = DVec3::X * speed;
    desc.angular_velocity = DVec3::Z * (-speed / r);
    let wheel = w.add_body(&desc).unwrap();
    let mut most = 0;
    for _ in 0..240 {
        w.step();
        most = most.max(w.substeps_last());
    }
    let (v, om) = w.velocity(wheel).unwrap();
    let tilt = (w.pose(wheel).unwrap().rotation * DVec3::X).angle_between(DVec3::Z);
    (most, tilt, v.z, (v + om.cross(DVec3::Y * -r)).length())
}

/// The wheel at 30 m/s (100 rad/s) touches the ground where the normal through its axle meets its tread, whatever
/// its angle: it keeps one substep a step, and after 1 s still rolls without slipping (under 1e-3 of its speed).
#[test]
fn a_free_wheel_rolling_on_its_tread_does_not_split_the_steps() {
    let (most, _, _, slip) = rolled(30.0, 1);
    assert_eq!(most, 1, "split to {most} substeps");
    assert!(slip < 1e-3 * 30.0, "slips at {slip} m/s");
}

/// A wheel rolling straight stays upright by symmetry, to 1e-3 rad of lean and 1 cm/s of drift in a second (#82; the
/// round 14 review, finding 4). It leaned 0.019 rad and drifted sideways at 0.57 m/s, half that at eight substeps, from
/// three faults in its two tread points: parry's normal on the ground's face tilted by its distance search's tolerance
/// (`kn-contact`, `face_normal`), parry's extra closest point duplicated one rim edge (`narrow.rs`), and each pass's
/// point-by-point sweep loaded the first point more, the same one each step, so the support was lopsided and the
/// spinning wheel's gyroscopic coupling turned the roll it gave into steering. The biased pass now corrects the points
/// together on the patch's rigid modes first (`kn-constraint`, `lone/solve/coarse.rs`), and the relaxing pass sweeps to
/// its velocity residual (measured: lean under 1e-3 rad at one substep).
#[test]
fn a_free_wheel_rolling_straight_stays_upright() {
    let (_, tilt, across, _) = rolled(30.0, 1);
    assert!(tilt < 1e-3 && across.abs() < 1e-2, "leans {tilt} rad, drifts {across} m/s");
}

/// A hub hinged about z to a fixed frame at `(0, 2, 0)`, spinning at 120 rad/s, with four 50 mm steel cubes welded to
/// it 0.3 m out at right angles (their composite's inertia is the same about x and y, so it spins on its axis), with no
/// gravity; and the hub's body.
fn spinning_hub(composites: bool) -> (World, crate::BodyId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    w.set_composites(composites);
    let at = DVec3::new(0.0, 2.0, 0.0);
    let frame = Shape::cuboid(DVec3::splat(0.1));
    let frame = w.add_body(&BodyDesc::fixed(frame, Material::STEEL, Pose::at(at - DVec3::Z * 0.3))).unwrap();
    let spin = DVec3::Z * 120.0;
    let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(0.1) };
    let mut desc =
        BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, DQuat::from_rotation_arc(DVec3::X, DVec3::Z)));
    desc.angular_velocity = spin;
    let hub = w.add_body(&desc).unwrap();
    w.set_group(frame, 1);
    w.set_group(hub, 1);
    for k in 0..4 {
        let angle = core::f64::consts::FRAC_PI_2 * f64::from(k);
        let r = DVec3::new(angle.cos(), angle.sin(), 0.0) * 0.3;
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(at + r));
        desc.angular_velocity = spin;
        desc.velocity = spin.cross(r);
        let cube = w.add_body(&desc).unwrap();
        w.set_group(cube, 1);
        let d = joint_here(&w, JointKind::Fixed, hub, cube, at + r * (0.275 / 0.3), DVec3::X);
        w.add_joint(hub, cube, &d).unwrap();
    }
    let d = joint_here(&w, JointKind::Hinge { limits: None }, frame, hub, at, DVec3::Z);
    w.add_joint(frame, hub, &d).unwrap();
    (w, hub)
}

/// Steps `w` 48 steps after the first: how many of them had a contact point, the fewest substeps such a step took, and
/// the hub's spin at the end, rad/s. The first step after the build is left out: it splits whatever the hub is near.
fn spin_by(mut w: World, hub: crate::BodyId) -> (usize, usize, f64) {
    w.step();
    let (mut touching, mut least) = (0, usize::MAX);
    for _ in 0..48 {
        w.step();
        if !w.contacts.points().is_empty() {
            touching += 1;
            least = least.min(w.substeps_last());
        }
    }
    (touching, least, w.velocity(hub).unwrap().1.z)
}

/// The hub of [`spinning_hub`] over a fixed steel plate 1.2 m square whose top is 10 mm below the cubes' bottoms, the
/// hub itself told to ignore it (round 13 review, risk 12). The cubes' flat contacts with the plate read the hub's
/// angle (0.5 rad a step against the 0.25 rad limit), so every step with one splits, merged or not; the exemption read
/// only the composite's first body's contacts, the hub's, and kept one substep. The plate pushes on nothing that moves
/// along its normal, so the hub keeps its spin. (This test once had a block 0.1 m beyond the cubes' corners, its points
/// found within the search's reach but never reached; those points are no longer found, §84.)
#[test]
fn a_contact_on_any_rider_of_a_spinning_composite_splits_the_steps() {
    for composites in [true, false] {
        let (mut w, hub) = spinning_hub(composites);
        let plate = Shape::cuboid(DVec3::new(1.2, 1.2, 0.1));
        let at = DVec3::new(0.0, 2.0, -0.025 - 0.01 - 0.05);
        let plate = w.add_body(&BodyDesc::fixed(plate, Material::STEEL, Pose::at(at))).unwrap();
        w.ignore_contacts(hub, plate);
        let (touching, least, spin) = spin_by(w, hub);
        assert!(touching > 0, "composites {composites}: no cube came near the plate");
        assert!(least >= 2, "composites {composites}: a step with a contact took {least} substeps");
        assert!((spin - 120.0).abs() < 1e-6, "composites {composites}: the hub turns at {spin} rad/s");
    }
}

/// The hub of [`spinning_hub`] with a fixed 0.1 m steel block whose near face is 50 mm beyond `0.3 + 0.025 √2` from the
/// axis, as in the round 14 finding on #74: the cubes' corners pass 59 mm from it, within the search's reach (the
/// margin and 36 m/s for a step, 0.17 m) and beyond the margin, so nothing touches, no point is held, and the hub
/// keeps its 120 rad/s (with no gravity and a free hinge its angular momentum about the hinge is kept; Goldstein,
/// *Classical Mechanics*, 3rd ed., section 1.2). With the contacts found once at the step's start and held through
/// its three substeps, a point between a cube's leading face and the block's corner, its plane carried forward as the
/// cube moved, stopped the hub dead in one step.
#[test]
fn a_hub_spinning_past_a_block_is_not_struck() {
    for composites in [true, false] {
        let (mut w, hub) = spinning_hub(composites);
        let near = 0.3 + 0.025 * core::f64::consts::SQRT_2 + 0.05;
        let block = Shape::cuboid(DVec3::splat(0.1));
        let at = DVec3::new(near + 0.05, 2.0, 0.0);
        w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::at(at))).unwrap();
        let (touching, _, spin) = spin_by(w, hub);
        assert_eq!(touching, 0, "composites {composites}: a point was held");
        assert!((spin - 120.0).abs() < 1e-6, "composites {composites}: the hub turns at {spin} rad/s");
    }
}

/// A contact the packed solver leaves unsettled is counted, never kept silently (the round 14 review, finding 5). The
/// free wheel of `rolled` at its first contact: with the relaxing pass capped at one sweep (`Settings::contact_sweeps`)
/// its two tread points cannot settle (the sweep moves them by about the speed gravity gave the wheel in the step,
/// 41 mm/s, against the 0.1 mm/s residual it must reach) and the world counts it each step; at the default cap the roll
/// settles every step and counts none, and its two tread points carry the same load to 1 % at first contact. A test
/// on the impulses' change against their size, as the pass once had, stopped there with the two loads 8 % apart.
#[test]
fn an_unsettled_contact_is_counted() {
    let run = |sweeps: usize, rolling: bool| {
        let mut w = World::new(Settings { contact_sweeps: sweeps, ..Settings::default() });
        ground(&mut w);
        let (r, half) = (0.3, 0.1);
        let shape = Shape::Cylinder { half_length: Meters::new(half), radius: Meters::new(r) };
        let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(0.0, r - 1e-4, 0.0), turn));
        desc.velocity = DVec3::X * 30.0;
        if rolling {
            desc.angular_velocity = DVec3::Z * (-30.0 / r);
        }
        w.add_body(&desc).unwrap();
        w.step();
        let loads: Vec<f64> = w.contacts.points().iter().map(|c| c.lambda_n).collect();
        for _ in 0..239 {
            w.step();
        }
        (w.unsettled(), loads)
    };
    // The coupled 6×6 patch solver settles a pure-rolling sticking wheel to machine precision in 1 sweep; a sliding
    // wheel falls back to the iterative sweep and must be counted as unsettled when capped at 1 sweep.
    let (capped, _) = run(1, false);
    let (sliding_settled, _) = run(Settings::default().contact_sweeps, false);
    let (settled, loads) = run(Settings::default().contact_sweeps, true);
    assert!(capped > 0, "one sweep a pass on a sliding wheel, and nothing was counted");
    assert_eq!(sliding_settled, 0, "{sliding_settled} unsettled sliding at the default cap");
    assert_eq!(settled, 0, "{settled} unsettled rolling at the default cap");
    let (lo, hi) = loads.iter().fold((f64::INFINITY, 0.0_f64), |(lo, hi), &l| (lo.min(l), hi.max(l)));
    assert!(loads.len() == 2 && hi - lo < 1e-2 * hi, "tread loads {loads:?}");
}

/// A round steel rod (0.04 m across, 0.6 m long) hung on a ball joint at one end, swung as a conical pendulum, with no
/// spin about its own axis: a symmetric body loaded only through its axis keeps its spin about that axis (Euler's
/// equations, `I₃ ω̇₃ = (I₁ − I₂) ω₁ ω₂ = 0`; Goldstein, *Classical Mechanics*, 3rd ed., section 5.6). Over 10 s its spin
/// stays under 1e-9 rad/s.
#[test]
fn a_round_rod_on_a_ball_joint_keeps_no_spin() {
    for substeps in [1, 4] {
        let mut w = World::new(Settings { substeps, ..Settings::default() });
        let top = DVec3::new(0.0, 3.0, 0.0);
        let post = w
            .add_body(&BodyDesc::fixed(
                Shape::cuboid(DVec3::splat(0.05)),
                Material::STEEL,
                Pose::at(top + DVec3::Y * 0.05),
            ))
            .unwrap();
        let axis = DVec3::new(0.5, -1.0, 0.2).normalize();
        let shape = Shape::Cylinder { half_length: Meters::new(0.3), radius: Meters::new(0.02) };
        let mut desc = BodyDesc::dynamic(
            shape,
            Material::STEEL,
            Pose::new(top + axis * 0.3, DQuat::from_rotation_arc(DVec3::X, axis)),
        );
        // Swung about the vertical and across, as a crane's steering cylinder swings with its lever.
        let swing = DVec3::new(0.3, 1.2, -0.4);
        let swing = swing - axis * swing.dot(axis);
        desc.angular_velocity = swing;
        desc.velocity = swing.cross(axis * 0.3);
        let rod = w.add_body(&desc).unwrap();
        let d = super::joint_here(&w, JointKind::Ball, post, rod, top, axis);
        w.add_joint(post, rod, &d).unwrap();
        let mut most: f64 = 0.0;
        for _ in 0..2400 {
            w.step();
            let (pose, (_, spin)) = (w.pose(rod).unwrap(), w.velocity(rod).unwrap());
            most = most.max(spin.dot(pose.rotation * DVec3::X).abs());
        }
        assert!(most < 1e-9, "{substeps} substeps: the rod spun at {most} rad/s about its own axis");
    }
}

/// #86: a steering linkage, closed. A 0.4 m steel lever turns on a vertical pin; a round barrel hangs on a ball at a
/// fixed base and its rod slides in it, the rod's eye on a ball at the lever's end (the joint that closes the loop).
/// A servo on the slider strokes it ±20 mm at 0.5 Hz. Barrel and rod are round and every load on them acts through
/// their common axis (the two balls' centres lie on it, the slider's line is it), so the pair's spin about that axis
/// is a free mode with no torque on it: it keeps its rate (Euler's equations, as in the test above; Goldstein, section
/// 5.6), here zero, to 1e-9 rad/s over 10 s. It drifted to 2.1e-6 rad/s.
#[test]
fn a_ball_eyed_cylinder_in_a_closed_loop_keeps_no_spin() {
    for substeps in [1, 4] {
        let mut w = World::new(Settings { substeps, ..Settings::default() });
        let pin = DVec3::new(0.0, 1.0, 0.0);
        let post = Shape::cuboid(DVec3::splat(0.05));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(pin + DVec3::Y * 0.06))).unwrap();
        let tip = pin + DVec3::new(0.4, -0.05, 0.0);
        let lever = Shape::cuboid(DVec3::new(0.4, 0.04, 0.04));
        let lever = w.add_body(&BodyDesc::dynamic(lever, Material::STEEL, Pose::at((pin + tip) * 0.5))).unwrap();
        let d = joint_here(&w, JointKind::Hinge { limits: None }, post, lever, pin, DVec3::Y);
        w.add_joint(post, lever, &d).unwrap();
        // The cylinder's line, from its base eye to the lever's tip, a little out of the lever's plane.
        let base = tip + DVec3::new(0.05, -0.08, -0.9);
        let axis = (tip - base).normalize();
        let turn = DQuat::from_rotation_arc(DVec3::X, axis);
        let anchor = Shape::cuboid(DVec3::splat(0.04));
        let anchor = w.add_body(&BodyDesc::fixed(anchor, Material::STEEL, Pose::at(base - axis * 0.03))).unwrap();
        let barrel = Shape::Cylinder { half_length: Meters::new(0.25), radius: Meters::new(0.04) };
        let barrel =
            w.add_body(&BodyDesc::dynamic(barrel, Material::STEEL, Pose::new(base + axis * 0.25, turn))).unwrap();
        let rod = Shape::Cylinder { half_length: Meters::new(0.25), radius: Meters::new(0.02) };
        let rod = w.add_body(&BodyDesc::dynamic(rod, Material::STEEL, Pose::new(tip - axis * 0.25, turn))).unwrap();
        for b in [post, lever, anchor, barrel, rod] {
            w.set_group(b, 1);
        }
        let d = joint_here(&w, JointKind::Ball, anchor, barrel, base, axis);
        w.add_joint(anchor, barrel, &d).unwrap();
        let mid = (base + tip) * 0.5;
        let d = joint_here(&w, JointKind::Slider { limits: None }, barrel, rod, mid, axis);
        let slider = w.add_joint(barrel, rod, &d).unwrap();
        let d = joint_here(&w, JointKind::Ball, rod, lever, tip, axis);
        let closing = w.add_joint(rod, lever, &d).unwrap();
        assert!(w.is_loop(closing), "the rod's eye should close the loop");
        let step = w.settings().step.value();
        let mut most: f64 = 0.0;
        for k in 0..2400_u32 {
            let t = f64::from(k) * step;
            let target = 0.02 * (core::f64::consts::PI * t).sin();
            let (x, v) = match w.joint_motion(slider) {
                Some(crate::JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
                _ => (0.0, 0.0),
            };
            let force = 2e4 * (target - x) - 400.0 * v;
            let drive = Drive::Force {
                force: kn_units::Newtons::new(force),
                damping: kn_units::NewtonSecondsPerMeter::new(0.0),
            };
            w.set_joint_drive(slider, drive);
            w.step();
            for b in [barrel, rod] {
                let (pose, (_, spin)) = (w.pose(b).unwrap(), w.velocity(b).unwrap());
                most = most.max(spin.dot(pose.rotation * DVec3::X).abs());
            }
        }
        assert!(most < 1e-9, "{substeps} substeps: the cylinder spun at {most} rad/s about its own axis");
    }
}

/// A tyre's rows written in its hub's frame (`tyres-tracks-rail.md` §4.2, K5): a row through a point on the rotor's
/// axle, its lever to the contact given as a moment in world axes, is the same row at any angle the rotor turns to,
/// so the 324 rad/s rotor of [`a_rotor_spinning_on_its_axis_does_not_split_the_steps`] keeps one substep a step. The
/// same row through the contact point itself, 50 mm below the axle on the rotor's rim, turns with the rotor, so the
/// rotor's turn is read and splits the steps.
#[test]
fn a_row_on_a_rotors_axle_does_not_split_the_steps_and_one_on_its_rim_does() {
    let rotor = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
    let rim = DVec3::new(0.0, -0.05, 0.0);
    let (axle, _) = spun_with(rotor, DVec3::ZERO, 1.0, Some((DVec3::ZERO, rim.cross(DVec3::X))));
    assert_eq!(axle, 1, "a row on the axle: {axle} substeps");
    let (on_rim, _) = spun_with(rotor, DVec3::ZERO, 1.0, Some((rim, DVec3::ZERO)));
    assert!(on_rim > 1, "a row on the rim: {on_rim} substeps");
}
