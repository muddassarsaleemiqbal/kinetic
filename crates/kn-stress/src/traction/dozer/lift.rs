//! The dozer's blade on its push arms: a steel box over an edge, on two arms pinned beside its tracks, lifted by two rams
//! from the hull's nose (or, on the bench without an engine, by a stiff motor in the arms' pins).
//!
//! The sizes are estimates of the 40 t class from its makers' data sheets: a 4 m blade of 3.6 t, 1.1 m of lift, 0.5 m
//! of dig, two rams of 120 mm bore.

use kn_couple_terrain::Shoe;
use kn_math::DVec3;
use kn_physics::{BodyId, Drive, JointId, JointKind, Pose, World};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

use super::machine::{BASE, EDGE};
use crate::machines::hydrostat::turning;
use crate::rig::Rig;
use crate::scenes::machine::{Act, pinned};
use crate::terrain::dozer::{HEIGHT, WIDTH};
use crate::traction::crawler::{PAN_ID, body, box_inertia};

/// The blade and each of its arms, kg; the blade's thickness, m.
const BLADE: f64 = 3600.0;
const ARM: f64 = 600.0;
const THICK: f64 = 0.4;
/// What it all weighs with its rams' steel, kg.
pub(super) const MASS: f64 = BLADE + 2.0 * ARM + 300.0;
/// The arms' pins from the hull's centre, m: 0.5 m over the stations' bottom, just ahead of the middle; and how far
/// each arm stands to the side, inside its track.
const PIN: DVec3 = DVec3::new(0.3, BASE + 0.5, 0.0);
const ASIDE: f64 = 0.95;
/// Each ram's pins: on the hull's nose, and on the blade's back from its edge, m; and how far to the side.
const NOSE: DVec3 = DVec3::new(2.3, 1.1, 0.0);
const BACK: DVec3 = DVec3::new(-0.35, 0.45, 0.0);
const RAMS: f64 = 0.6;
/// The rams: bore, rod, stroke, and their hoses' length, m; and how far the rod is out with the blade at its highest.
const RAM: (f64, f64, f64, f64) = (0.120, 0.085, 1.6, 4.0);
const SPARE: f64 = 0.03;
/// The blade's underside's plates' numbers among the machine's pans.
const SOLE: u32 = 90;
/// How high over the stations' bottom the edge can be, m.
const RANGE: [f64; 2] = [-0.5, 1.1];
/// The bench's stiff motor in the arms' pins, N m s/rad.
const MOTOR: f64 = 1e8;
/// How fast the operator closes on the height he wants, 1/s, and how fast the blade goes at most, m/s.
const CLOSE: f64 = 6.0;
const FASTEST: f64 = 0.5;

/// The blade's lift.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Lift {
    /// The arms' pin under the hull, and whether rams work it.
    pin: JointId,
    rams: bool,
    /// The blade's body and its edge's middle in that body's axes.
    plate: (BodyId, DVec3),
}

/// The underside of the blade `plate` of machine `id`, whose edge's middle is at `edge` in its frame: two steel plates the
/// blade's thickness long, one each side. A cutting edge stands on its box, and a machine that presses it down lifts its
/// own nose.
pub(super) fn sole(world: &mut World, (plate, id): (BodyId, u32), edge: DVec3) -> Option<Vec<Shoe>> {
    let size = [THICK, 0.5 * WIDTH].map(Meters::new);
    let side = |world: &mut World, k: u32, z: f64| {
        let middle = edge + DVec3::new(-0.5 * THICK, 0.0, z * WIDTH);
        Shoe::pan(world, (plate, PAN_ID + id * 100 + SOLE + k), middle, size).ok()
    };
    Some(vec![side(world, 0, -0.25)?, side(world, 1, 0.25)?])
}

/// The arm's angle from level, rad, that sets the edge `height` over the stations' bottom.
fn angle(height: f64) -> f64 {
    let arm = EDGE - PIN;
    let from = libm::atan2(arm.y, arm.x);
    libm::asin(((height + BASE - PIN.y) / arm.length()).clamp(-1.0, 1.0)) - from
}

/// The hull's frame's point that `p`, on the blade as it was built, is at with the arms turned by `turned`.
fn moved(p: DVec3, turned: f64) -> DVec3 {
    PIN + kn_math::DQuat::from_rotation_z(turned) * (p - PIN)
}

/// A ram's length between its pins with the arms turned by `turned`, m.
fn ram(turned: f64) -> f64 {
    (moved(EDGE + BACK, turned) - NOSE).length()
}

impl Lift {
    /// The blade under `hull`, which stands at `pose`, in collision group `id`: the lift, the blade's body, its edge's
    /// middle in that body's frame, and its rams where `rams` work it.
    pub(super) fn new(
        world: &mut World,
        (hull, id): (BodyId, u32),
        pose: Pose,
        rams: bool,
    ) -> Option<(Self, BodyId, DVec3, Vec<Act>)> {
        let at = |p: DVec3| Pose::new(pose.transform_point(p), pose.rotation);
        let size = DVec3::new(THICK, HEIGHT, WIDTH);
        let middle = EDGE + DVec3::new(-0.5 * THICK, 0.5 * HEIGHT, 0.0);
        let blade = body(world, (BLADE, size), box_inertia(BLADE, size), at(middle), id)?;
        let long = EDGE.x - THICK - PIN.x;
        let size = DVec3::new(long, 0.3, 0.2);
        let arm = |world: &mut World, z: f64| {
            let middle = PIN + DVec3::new(0.5 * long, 0.0, z);
            body(world, (ARM, size), box_inertia(ARM, size), at(middle), id)
        };
        let arms = [arm(world, -ASIDE)?, arm(world, ASIDE)?];
        let mut rig = Rig::new(world, id);
        let z = pose.rotation * DVec3::Z;
        let [low, high] = RANGE.map(|h| Radians::new(angle(h)));
        let hinge = JointKind::Hinge { limits: Some([low, high]) };
        let [left, right] = arms;
        let pin = rig.joint(hinge, hull, left, pose.transform_point(PIN), z)?;
        let end = |z: f64| pose.transform_point(PIN + DVec3::new(long, 0.0, z));
        rig.joint(JointKind::Fixed, left, blade, end(-ASIDE), z)?;
        rig.joint(JointKind::Fixed, blade, right, end(ASIDE), z)?;
        let mut acts = Vec::new();
        if rams {
            let shut = ram(angle(RANGE[1])) - SPARE;
            for side in [-RAMS, RAMS] {
                let side = DVec3::Z * side;
                let pins = (pose.transform_point(NOSE + side), pose.transform_point(EDGE + BACK + side), z);
                pinned(&mut rig, &mut acts, (hull, blade), pins, RAM, ram(0.0) - shut)?;
            }
        }
        Some((Self { pin, rams, plate: (blade, EDGE - middle) }, blade, EDGE - middle, acts))
    }

    /// The blade's body.
    pub(super) const fn plate(&self) -> BodyId {
        self.plate.0
    }

    /// Its edge's middle in its axes.
    pub(super) const fn edge(&self) -> DVec3 {
        self.plate.1
    }

    /// How high the edge is over the stations' bottom, in the hull's frame, m.
    pub(super) fn height(&self, world: &World) -> f64 {
        moved(EDGE, turning(world, self.pin).0).y - BASE
    }

    /// Works the blade toward `want` over the stations' bottom: the flow its rams need together, m³/s, out positive.
    pub(super) fn work(&self, world: &mut World, want: f64) -> f64 {
        let turned = turning(world, self.pin).0;
        let goal = angle(want.clamp(RANGE[0], RANGE[1]));
        let long = (EDGE - PIN).length();
        let rate = ((goal - turned) * CLOSE).clamp(-FASTEST / long, FASTEST / long);
        if !self.rams {
            let (torque, damping) = (NewtonMeters::new(MOTOR * rate), NewtonMeterSecondsPerRadian::new(MOTOR));
            world.set_joint_drive(self.pin, Drive::Torque { torque, damping });
            return 0.0;
        }
        let d = 1e-4;
        let rod = rate * (ram(turned + d) - ram(turned - d)) / (2.0 * d);
        let (bore, thin, ..) = RAM;
        let face = if rod > 0.0 { bore * bore } else { bore * bore - thin * thin };
        2.0 * rod * 0.25 * core::f64::consts::PI * face
    }
}
