//! The gear train: a motor turns an input shaft that drives three 17:51 spur-gear stages (27:1) to an output shaft
//! with a striped drum and a brake. Module 10 mm (ISO 54), pressure angle 20° (ISO 53), each pair at its true
//! centre distance of 340 mm. The shafts' speeds and torques are the solver's own.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, CouplingDesc, CouplingId, Drive, JointDesc, JointFriction, JointId, JointKind, Material, Pose,
    Shape,
};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use crate::gears::{GearSpec, centre_distance, iso_54_module};
use crate::look::Look;
use crate::sim::Lab;

/// A gear train in the world, and its motor and brake.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Train {
    /// The four shafts' hinges, input first.
    pub(crate) shafts: [JointId; 4],
    /// The three meshes: stage k couples shaft k to shaft k + 1.
    pub(crate) meshes: [CouplingId; 3],
    /// The motor's stall torque.
    pub(crate) stall: NewtonMeters,
    /// The motor's no-load speed, in rad/s.
    pub(crate) free_speed: f64,
    /// The output brake's holding torque.
    pub(crate) brake: NewtonMeters,
}

/// Pinion and wheel tooth counts: 17 is the fewest a 20° pinion takes without undercut (Shigley, eq. 13-11).
const PINION: u32 = 17;
const WHEEL: u32 = 51;
/// Face width of each gear, and the axial spacing of the gear planes.
const FACE: f64 = 0.04;
const PLANE: f64 = 0.06;
/// The output brake's dry-friction torque: the motor holds it at about 22 N·m and 53 rpm.
const BRAKE: NewtonMeters = NewtonMeters::new(600.0);
/// The housing's and the motor's paint.
const HOUSING: [u8; 3] = [62, 78, 70];
const MOTOR: [u8; 3] = [40, 60, 96];
/// Height of the shafts above the ground.
const HEIGHT: f64 = 1.4;

/// Shafts lie along the world z axis; bodies' own x axes are turned onto it.
fn along_z() -> DQuat {
    DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2)
}

/// A shaft's hinge at `centre` on a fixed body standing at `base`: the axis is world z, which is the shaft's own
/// x. The anchor and frame on the base are in the base's own coordinates.
fn bearing(base: &Pose, centre: DVec3) -> JointDesc {
    let to_base = base.rotation.inverse();
    let anchor = to_base * (centre - base.position);
    let mut joint = JointDesc::new(JointKind::Hinge { limits: None }, anchor, DVec3::ZERO, DVec3::X);
    joint.frame_parent = to_base * DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    joint.frame_child = DQuat::IDENTITY;
    joint
}

/// Builds the train with its back plate standing at `at`.
pub(super) fn gear_train(lab: &mut Lab, at: DVec3) {
    let Some(module) = iso_54_module(10.0) else { return };
    // Seen along a shaft, the next shaft is at the gear's local angle −90° (world +x). A pinion's tooth points at
    // it, so the wheel must show a space there: tooth 0 half a pitch past +90°.
    let pinion = GearSpec { module, teeth: PINION, face: FACE, phase: -core::f64::consts::FRAC_PI_2 };
    let wheel_phase = core::f64::consts::FRAC_PI_2 + core::f64::consts::PI / f64::from(WHEEL);
    let wheel = GearSpec { module, teeth: WHEEL, face: FACE, phase: wheel_phase };
    let a = centre_distance(&pinion, &wheel);
    let plate_at = at + DVec3::new(0.0, (HEIGHT + 0.4) / 2.0, -0.08);
    let plate_shape = Shape::cuboid(DVec3::new(3.0 * a + 0.8, HEIGHT + 0.4, 0.03));
    let Some(plate) =
        lab.add(BodyDesc::fixed(plate_shape, Material::STEEL, Pose::at(plate_at)), Look::Painted(HOUSING))
    else {
        return;
    };
    let motor_at = at + DVec3::new(-1.5 * a, HEIGHT, -0.22);
    let motor_shape = Shape::Cylinder { half_length: Meters::new(0.11), radius: Meters::new(0.09) };
    let motor_pose = Pose::new(motor_at, along_z());
    let Some(motor) = lab.add(BodyDesc::fixed(motor_shape, Material::STEEL, motor_pose), Look::Painted(MOTOR)) else {
        return;
    };
    let mut shafts = Vec::new();
    let mut gears: Vec<[Option<BodyId>; 2]> = Vec::new();
    for i in 0..4_u32 {
        let centre = at + DVec3::new((f64::from(i) - 1.5) * a, HEIGHT, 0.06);
        let shaft_shape = Shape::Cylinder { half_length: Meters::new(0.2), radius: Meters::new(0.02) };
        let Some(shaft) =
            lab.add(BodyDesc::dynamic(shaft_shape, Material::STEEL, Pose::new(centre, along_z())), Look::Plain)
        else {
            return;
        };
        let (base, base_pose) = if i == 0 { (motor, motor_pose) } else { (plate, Pose::at(plate_at)) };
        let mut joint = bearing(&base_pose, centre);
        if i == 3 {
            joint = joint.with_friction(JointFriction { torque: BRAKE, ..JointFriction::default() });
        }
        let Ok(hinge) = lab.world.add_joint(base, shaft, &joint) else { return };
        lab.world.ignore_contacts(shaft, plate);
        shafts.push(hinge);
        // Plane k (k = 0..3) carries stage k: shaft i's wheel in plane i − 1, its pinion in plane i.
        let mut on_shaft = [None, None];
        for (slot, spec, plane) in [(0, wheel, i.checked_sub(1)), (1, pinion, (i < 3).then_some(i))] {
            let Some(plane) = plane else { continue };
            if let Some(place) = on_shaft.get_mut(slot) {
                *place = fix(lab, shaft, centre, spec, plane);
            }
        }
        if i == 3 {
            let drum = Shape::Cylinder { half_length: Meters::new(0.025), radius: Meters::new(0.18) };
            let at_drum = at + DVec3::new(1.5 * a, HEIGHT, 0.03 + 3.0 * PLANE);
            let Some(body) =
                lab.add(BodyDesc::dynamic(drum, Material::STEEL, Pose::new(at_drum, along_z())), Look::Striped)
            else {
                return;
            };
            let weld =
                JointDesc::new(JointKind::Fixed, DVec3::new(at_drum.z - centre.z, 0.0, 0.0), DVec3::ZERO, DVec3::X);
            let _ = lab.world.add_joint(shaft, body, &weld);
        }
        gears.push(on_shaft);
    }
    couple(lab, &shafts, &gears);
}

/// Welds a gear onto a shaft in a plane; returns its body.
fn fix(lab: &mut Lab, shaft: BodyId, centre: DVec3, spec: GearSpec, plane: u32) -> Option<BodyId> {
    let z = 0.03 + PLANE * f64::from(plane) - 0.06;
    let pose = Pose::new(centre + DVec3::new(0.0, 0.0, z), along_z());
    let body = lab.add(BodyDesc::dynamic(spec.shape(), Material::STEEL, pose), Look::Gear(spec))?;
    let weld = JointDesc::new(JointKind::Fixed, DVec3::new(z, 0.0, 0.0), DVec3::ZERO, DVec3::X);
    lab.world.add_joint(shaft, body, &weld).ok().map(|_| body)
}

/// Couples each stage, stops its two gears colliding (their coupling is the tooth contact), and fits the motor
/// and the output brake.
fn couple(lab: &mut Lab, shafts: &[JointId], gears: &[[Option<BodyId>; 2]]) {
    let mut meshes = Vec::new();
    for k in 0..3 {
        let (Some(&driver), Some(&driven)) = (shafts.get(k), shafts.get(k + 1)) else { return };
        let terms = vec![(driver, f64::from(PINION)), (driven, f64::from(WHEEL))];
        let Ok(mesh) = lab.world.add_coupling(&CouplingDesc { terms }) else { return };
        meshes.push(mesh);
        if let (Some(Some(p)), Some(Some(w))) = (gears.get(k).map(|g| g[1]), gears.get(k + 1).map(|g| g[0])) {
            lab.world.ignore_contacts(p, w);
        }
    }
    let (Ok(shafts), Ok(meshes)) = (<[JointId; 4]>::try_from(shafts), <[CouplingId; 3]>::try_from(meshes)) else {
        return;
    };
    let (stall, free_speed) = (NewtonMeters::new(40.0), 120.0 * core::f64::consts::TAU / 60.0);
    // The motor's straight torque-speed line (`readouts::motor_torque`), its slope solved implicitly by the drive.
    let damping = NewtonMeterSecondsPerRadian::new(stall.value() / free_speed);
    lab.world.set_joint_drive(shafts[0], Drive::Torque { torque: stall, damping });
    lab.readouts.trains.push(Train { shafts, meshes, stall, free_speed, brake: BRAKE });
}
